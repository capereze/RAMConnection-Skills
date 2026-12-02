"""Family: single tee (WT), all bolted, beam to column flange (RCSA Bentley.AISC.TeeBCF).

WT stem bolted to one side of the beam web (single shear), WT flange bolted to the column flange (2 bolts
per row at gage g). Local frame: x along the beam from the column flange face, y up, z across the beam
web (web mid-surface at z = 0, stem on +z). Written with y (vertical) along global Z.
"""
from aui import AuiModel, cells, unique_sorted
from sections import lookup
from supports import support_face, contact_t, beam_cope, support_section
from welds import Welds, forces as weld_forces, plo_lines as weld_plo_lines

# 1-3 are supports.SUPPORT_GROUPS.
GROUPS = {"sup_flange": 1, "sup_web": 2, "col_contact": 3, "tee_flange": 4, "tee_stem": 5, "beam_flange": 6,
          "beam_web": 7, "bolts_beam": 8, "bolts_support": 9, "contact": 10, "weld_strip": 11}

DEFAULTS = {
    "setback": 0.5,
    "stub_length": 36.0,
    "support_half_length": 36.0,
    "basis": "bolts",         # inflection at the beam-side bolt line (default), "support" (column face) or "tip"
    "mesh_fine": 0.5,
    "mesh_coarse": 1.0,
    "bolt_offset": 0.05,
    "contact": True,          # compression-only springs tee flange -> column flange
    "k_contact": 10000.0,     # kip/in^3
    "steps": 10,
    "lateral_brace": True,   # fix the out-of-plane displacement of the beam tip flanges (slab bracing)
    "k_weld": 1.0e4,          # kip/in per weld node and direction (welded stem / flange)
    "k_weld_rot": 1.0e3,      # kip-in/rad per weld node
}

_LAST = {"welds": []}         # weld names of the last build (read by plo; validate.py restores them for summarize)


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    sup_key = "girder" if q.get("support") == "girder" else "column"
    bm, sup = lookup(q["beam"]["section"], sections_dir), support_section(lookup(q[sup_key]["section"], sections_dir))
    tee = lookup(q["tee"]["section"], sections_dir)
    bb, bs, V = q.get("bolts_beam"), q.get("bolts_support"), float(q["load"]["V"])
    weld_b, weld_s = q.get("beam_side") == "welded", q.get("support_side") == "welded"
    La, g = q["tee"]["length"], (None if weld_s else bs["gage"])
    dt, bft, tft, twt = tee["d"], tee["bf"], tee["tf"], tee["tw"]

    ybf, bf, tw, tfb = (bm["d"] - bm["tf"]) / 2.0, bm["bf"], bm["tw"], bm["tf"]
    zs = tw / 2.0 + twt / 2.0                     # stem mid-surface
    xh = tft / 2.0                                # tee flange mid-surface
    x_bb = None if weld_b else dt - bb["leh"]     # beam-side bolt line (Leh from the stem tip)
    x_b0, x_tip = (q["setback"] if q["setback"] >= 0.25 else 0.5), q["stub_length"]
    if not weld_b and x_bb - x_b0 < 0.5:
        raise ValueError("Beam-side bolts too close to the beam end")
    if weld_b and dt - x_b0 < 1.0:
        raise ValueError("Stem too short past the beam end for the weld")
    if not weld_s and g / 2.0 - twt / 2.0 < bs["dia"]:
        raise ValueError("Support gage too small for the stem")

    y_top = bm["d"] / 2.0 - q["tee"]["dtop"] if q["tee"].get("dtop") is not None else La / 2.0
    y_t = [y_top - La, y_top]
    rb = [] if weld_b else [y_top - bb["lev"] - i * bb["pitch"] for i in range(int(bb["n"]))][::-1]
    rs = [] if weld_s else [y_top - bs["lev"] - i * bs["pitch"] for i in range(int(bs["n"]))][::-1]
    if y_t[1] > ybf - tfb / 2.0 or y_t[0] < -ybf + tfb / 2.0:
        raise ValueError("Tee does not fit between the beam flanges")
    if (rb or rs) and min((rb or rs)[0], (rs or rb)[0]) - y_t[0] < 0.5:
        raise ValueError("Bolt rows do not fit in the tee length")

    m = AuiModel("RCSA ST %s %s to %s V=%g kip" % ({"column_web": "BCW", "girder": "BG"}.get(q.get("support"), "BCF"),
                                                 q["beam"]["section"], q[sup_key]["section"], V),
                 default_mesh=q["mesh_fine"] if (weld_b or weld_s) else q["mesh_coarse"])
    fine, coarse, L = q["mesh_fine"], q["mesh_coarse"], q["support_half_length"]
    ya = unique_sorted(y_t + rb + rs)
    zt = ([zs - bft / 2.0, zs, zs + bft / 2.0] if weld_s else
          [zs - bft / 2.0, zs - g / 2.0, zs, zs + g / 2.0, zs + bft / 2.0])
    x_face, fixed = support_face(m, q, sup, unique_sorted([-L, L] + ya), y_t, [zt], fine, coarse, L, beam_bf=bf,
                                 beam_d=bm["d"])
    y_cope, ct = beam_cope(q, sup, bm["d"], x_b0)
    if y_cope is not None and y_t[1] > y_cope:
        raise ValueError("Tee extends above the cope")

    yw = unique_sorted([-ybf, ybf] + ya + ([y_cope] if y_cope is not None else []))
    zf = [-bf / 2.0, 0.0, bf / 2.0]
    tip_web = [m.line((x_tip, y0, 0.0), (x_tip, y1, 0.0)) for y0, y1 in cells(yw)]
    tip_top = [m.line((x_tip, ybf, z0), (x_tip, ybf, z1)) for z0, z1 in cells(zf)]
    tip_bot = [m.line((x_tip, -ybf, z0), (x_tip, -ybf, z1)) for z0, z1 in cells(zf)]

    off = q["bolt_offset"]
    bolts_beam, bolts_sup, spiders = [], [], []
    for y in rb:
        a, b = (x_bb, y, zs - off), (x_bb, y, off)
        bolts_beam.append(m.line(a, b))
        spiders += [(m.p(*a), GROUPS["tee_stem"]), (m.p(*b), GROUPS["beam_web"])]
    for y in rs:
        for z in (zs - g / 2.0, zs + g / 2.0):
            d, e = (xh + off, y, z), (x_face - off, y, z)
            bolts_sup.append(m.line(d, e))
            spiders += [(m.p(*d), GROUPS["tee_flange"]), (m.p(*e), GROUPS["col_contact"])]

    wl = Welds(m, fine, GROUPS["weld_strip"])
    yl = [y for y in ya if y_t[0] - 1e-6 <= y <= y_t[1] + 1e-6]
    if weld_b:
        wl.strip("beam_stem_toe", [(dt, y, zs) for y in yl], [(dt, y, 0.0) for y in yl])
    if weld_s:
        for z, side in ((zs - bft / 2.0, "left"), (zs + bft / 2.0, "right")):
            wl.strip("support_flange_toe_" + side, [(xh, y, z) for y in yl], [(x_face, y, z) for y in yl])

    x_stem = [xh, dt] if weld_b else [xh, x_bb, dt]
    for y0, y1 in cells(ya):
        for z0, z1 in cells(zt):
            m.surf([(xh, y0, z0), (xh, y1, z0), (xh, y1, z1), (xh, y0, z1)], GROUPS["tee_flange"], fine, mapped=True)
        for x0, x1 in cells(x_stem):
            m.surf([(x0, y0, zs), (x1, y0, zs), (x1, y1, zs), (x0, y1, zs)], GROUPS["tee_stem"], fine)

    x_web = [x_b0, dt, x_tip] if weld_b else [x_b0, x_bb, x_tip]
    for x0, x1 in cells(unique_sorted(x_web + ([ct] if y_cope is not None else []))):
        coped = y_cope is not None and x1 <= ct + 1e-6
        for y0, y1 in cells(yw):
            if coped and y0 >= y_cope - 1e-6:
                continue
            m.surf([(x0, y0, 0.0), (x1, y0, 0.0), (x1, y1, 0.0), (x0, y1, 0.0)], GROUPS["beam_web"], fine)
        for yf in ((-ybf,) if coped else (ybf, -ybf)):
            for z0, z1 in cells(zf):
                m.surf([(x0, yf, z0), (x1, yf, z0), (x1, yf, z1), (x0, yf, z1)], GROUPS["beam_flange"], fine)

    m.material_elastic(1)
    nc_tee = "DOMAIN" if wl.items else "ALL"
    for name, t in (("sup_flange", sup["tf"]), ("sup_web", sup["tw"]), ("col_contact", contact_t(q, sup)),
                    ("tee_flange", tft), ("tee_stem", twt), ("beam_flange", tfb), ("beam_web", tw)):
        m.shell_group(GROUPS[name], t, ncoincide=nc_tee if name.startswith("tee") else "ALL")
    if wl.items:
        m.shell_group(GROUPS["weld_strip"], twt, ncoincide="DOMAIN")

    if bolts_beam:
        m.bolt_beams(GROUPS["bolts_beam"], 1, bb["dia"], bolts_beam, orient=(0.0, 0.0, 1.0))
    if bolts_sup:
        m.bolt_beams(GROUPS["bolts_support"], 1, bs["dia"], bolts_sup, orient=(0.0, 0.0, 1.0))
    for master, grp in spiders:
        dia = bs["dia"] if grp in (GROUPS["col_contact"], GROUPS["tee_flange"]) else bb["dia"]
        m.spider(master, grp, round(dia / 2.0 + 0.175, 3))
    if q["contact"]:
        kc = q["k_contact"]
        # Non-coincident flange->flange nodes: springs act along the joining line, elongation positive.
        m.nonlinear_k(1, [(1.0, 1.0e-5 * kc), (0.0, 0.0), (-1.0, -kc)])
        m.propertyset(1, nk=1, area=True)
        m.spring_group(GROUPS["contact"], 1)
        m.elfaceset_group(1, GROUPS["tee_flange"])
        m.elfaceset_group(2, GROUPS["col_contact"])
        m.spring_elfacesets(GROUPS["contact"], [(1, 1, 1, 2, 1, 1)])
    if wl.items:
        wl.emit(q["k_weld"], q["k_weld_rot"])
    _LAST["welds"] = wl.names
    m.fix_lines(fixed)
    if q["lateral_brace"]:
        # Local z = global -Y with the default rotation.
        m.add("FIXITY NAME=LATERAL", "Y-TRANSLATION", "DATAEND")
        m.fix_lines(tip_top + tip_bot, "LATERAL")

    x_infl = {"bolts": dt if weld_b else x_bb, "support": 0.0, "tip": x_tip}[q["basis"]]
    couple = V * (x_tip - x_infl) / (2.0 * ybf) / bf
    loads = [(-V / (2.0 * ybf), tip_web, 13)]
    if couple:
        loads += [(-couple, tip_top, 11), (couple, tip_bot, 11)]
    m.line_loads(loads)
    if q["contact"] or wl.items:
        m.ramp(q["steps"])

    info = {
        "groups": GROUPS, "beam_bolt_rows": rb, "support_bolt_rows": rs, "x_beam_bolts": x_bb,
        "tee": {"d": dt, "bf": bft, "tf": tft, "tw": twt, "length": La}, "welds": wl.info(),
        "expected": {"V_total": V, "beam_bolt_uniform": V / len(rb) if rb else None,
                     "support_bolt_uniform": V / (2 * len(rs)) if rs else None,
                     "beam_weld_uniform_kip_per_in": V / La if weld_b else None,
                     "support_weld_uniform_kip_per_in": V / (2 * La) if weld_s else None,
                     "moment_at_face_basis_bolts": V * x_infl},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells; stem on one side of the beam web (single shear).",
            ("Stem welded to the beam web along its toe (%.2f in), weld strip + springs k = %g kip/in per node."
             % (La, q["k_weld"])) if weld_b else
            "Beam-side bolts: 1 beam element per bolt with washer spiders on each ply; no pretension.",
            ("Tee flange welded to the support along both toes (%.2f in each), weld strips + springs." % La)
            if weld_s else "Support bolts: 1 beam element per bolt with washer spiders; no pretension.",
            ("Tee flange bears on the column flange: compression-only area springs %g kip/in^3." % q["k_contact"])
            if q["contact"] else "No tee-to-column contact.",
            "Beam stub %.1f in, inflection at %s (x = %.2f in); column stub +/- %.1f in fixed." %
            (x_tip, q["basis"], x_infl, L),
        ] + (["Beam tip flanges braced out of plane (one-sided connection)."] if q["lateral_brace"] else []),
    }
    return m, info


def plo(case):
    g = GROUPS
    return "\n".join([
        "FILEECHO OPTION=FILE FILE='post.plg'", "FILELOG OPTION=FILE FILE='post.plg'",
        "CONTROL PROMPT=NO", "FILELIST OPTION=FILE FILE='post.pls'",
        "LOADPORTHOLE CREATE '%s.por'" % case, "RESPRANGE LOAD-STEP TSTART=LATEST",
        "ZONEMAX ZONENAME=WHOLE_MODEL TYPE=MAXIMUM NUMBER=1 VARIABLES=X-REACTION_SUM Y-REACTION_SUM Z-REACTION_SUM",
        "ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T" % g["bolts_beam"],
        "ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T" % g["bolts_support"],
        "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["contact"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["tee_flange"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["tee_stem"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["beam_web"],
    ] + weld_plo_lines(_LAST["welds"]) + [
        "QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Beam bolt shear; support bolt shear/axial (node 1, bottom row first; axial < 0 = tension); contact."""
    import re
    out = {"beam_bolt_shear": [], "support_bolt_shear": [], "support_bolt_axial": [],
           "contact_compression_total": 0.0, "peaks": {}}
    zone, var = None, None
    for s in pls.splitlines():
        m = re.search(r"(?:Listing for|Scanning for maximum in) zone (\w+)", s)
        if m:
            zone = m.group(1)
        m = re.match(r"\s*Variable (\S+):", s)
        if m:
            var = m.group(1)
        m = re.match(r"\s*Local node 1\s+(\S+)\s+(\S+)\s+(\S+)", s)
        if m:
            r, sv, t = (float(v) for v in m.groups())
            if zone == "EG%d" % GROUPS["bolts_beam"]:
                out["beam_bolt_shear"].append(round((sv * sv + t * t) ** 0.5, 3))
            elif zone == "EG%d" % GROUPS["bolts_support"]:
                out["support_bolt_shear"].append(round((sv * sv + t * t) ** 0.5, 3))
                out["support_bolt_axial"].append(round(r, 3))
        m = re.match(r"\s*Int point 1\s+(-?\d\.\d+E[+-]\d+)", s)
        if m and zone == "EG%d" % GROUPS["contact"] and float(m.group(1)) < 0:
            out["contact_compression_total"] += float(m.group(1))
        m = re.match(r"\s*(-?\d\.\d+E[+-]\d+), time", s)
        if m and var:
            if var.endswith("REACTION_SUM"):
                out[var] = round(float(m.group(1)), 4)
            else:
                out["peaks"].setdefault("%s %s" % (zone, var), float(m.group(1)))
    out["contact_compression_total"] = round(out["contact_compression_total"], 2)
    welds = weld_forces(pls, _LAST["welds"])
    if welds:
        out["welds"] = welds
    return out
