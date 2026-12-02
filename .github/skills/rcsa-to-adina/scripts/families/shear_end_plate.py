"""Family: shear end plate, bolted to the column flange (RCSA Bentley.AISC.EPShearBCF, Bolted).

Plate welded to the beam web (both sides, along the plate length), bolted to the column flange with
nr rows x 2 bolts at gage g. Local frame: x along the beam from the column flange face, y up, z across
the beam web (web at z = 0). Plate mid-surface at x = tp/2; the beam web runs into it (weld = shared
nodes), the beam flanges stop at the plate face. Written with y (vertical) along global Z.
"""
from aui import AuiModel, cells, unique_sorted
from sections import lookup
from supports import support_face, contact_t, beam_cope, support_section
from welds import Welds, forces as weld_forces, plo_lines as weld_plo_lines

# 1-3 are supports.SUPPORT_GROUPS.
GROUPS = {"sup_flange": 1, "sup_web": 2, "col_contact": 3, "plate": 4, "beam_flange": 5, "beam_web": 6,
          "bolts": 7, "contact": 8, "weld_strip": 9}

DEFAULTS = {
    "stub_length": 36.0,
    "support_half_length": 36.0,
    "basis": "support",       # inflection at the column face (RCSA basis), "weld" (plate face) or "tip"
    "mesh_fine": 0.5,
    "mesh_coarse": 1.0,
    "bolt_offset": 0.05,
    "contact": True,          # compression-only springs plate -> column flange
    "k_contact": 10000.0,     # kip/in^3
    "steps": 10,
    "k_weld": 1.0e4,          # kip/in per weld node and direction (plate welded to the support)
    "k_weld_rot": 1.0e3,      # kip-in/rad per weld node
}

_LAST = {"welds": []}         # weld names of the last build (read by plo; validate.py restores them for summarize)


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    sup_key = "girder" if q.get("support") == "girder" else "column"
    bm, sup = lookup(q["beam"]["section"], sections_dir), support_section(lookup(q[sup_key]["section"], sections_dir))
    pl, bo, V = q["plate"], q.get("bolts"), float(q["load"]["V"])
    weld_s = q.get("support_side") == "welded"
    weld_b = q.get("weld_model", "rigid") == "springs"
    if weld_s and weld_b:
        raise ValueError("weld_model springs (beam weld) with a plate welded to the support is not implemented: "
                         "one spring weld interface per model")
    tp, Lp, B = pl["t"], pl["length"], pl["width"]
    if not weld_s:
        n, s, g, lev, dia = int(bo["n"]), bo["pitch"], bo["gage"], bo["lev"], bo["dia"]

    ybf, bf, tw, tfb = (bm["d"] - bm["tf"]) / 2.0, bm["bf"], bm["tw"], bm["tf"]
    xp, x_tip = tp / 2.0, q["stub_length"]
    y_top = bm["d"] / 2.0 - pl["dtop"] if pl.get("dtop") is not None else Lp / 2.0
    y_pl = [y_top - Lp, y_top]
    rows = [] if weld_s else [y_top - lev - i * s for i in range(n)][::-1]
    if y_pl[1] > ybf - tfb / 2.0 or y_pl[0] < -ybf + tfb / 2.0:
        raise ValueError("Plate does not fit between the beam flanges")
    if rows and rows[0] - y_pl[0] < 0.5:
        raise ValueError("Bolt rows do not fit in the plate length")
    if not weld_s and g / 2.0 - tw / 2.0 < dia:
        raise ValueError("Gage too small for the beam web")

    m = AuiModel("RCSA EP shear %s %s to %s V=%g kip" % ({"column_web": "BCW", "girder": "BG", "hss_face": "HSS"}.get(q.get("support"), "BCF"),
                                                       q["beam"]["section"], q[sup_key]["section"], V),
                 default_mesh=q["mesh_fine"] if (weld_s or weld_b) else q["mesh_coarse"])
    fine, coarse, L = q["mesh_fine"], q["mesh_coarse"], q["support_half_length"]
    yp = unique_sorted(y_pl + rows)
    zp = [-B / 2.0, 0.0, B / 2.0] if weld_s else [-B / 2.0, -g / 2.0, 0.0, g / 2.0, B / 2.0]
    x_face, fixed = support_face(m, q, sup, unique_sorted([-L, L] + yp), y_pl, [zp], fine, coarse, L, beam_bf=bf,
                                 beam_d=bm["d"])
    y_cope, ct = beam_cope(q, sup, bm["d"], tp)
    if y_cope is not None and y_pl[1] > y_cope:
        raise ValueError("End plate extends above the cope")

    yw = unique_sorted([-ybf, ybf] + yp + ([y_cope] if y_cope is not None else []))
    zf = [-bf / 2.0, 0.0, bf / 2.0]
    tip_web = [m.line((x_tip, y0, 0.0), (x_tip, y1, 0.0)) for y0, y1 in cells(yw)]
    tip_top = [m.line((x_tip, ybf, z0), (x_tip, ybf, z1)) for z0, z1 in cells(zf)]
    tip_bot = [m.line((x_tip, -ybf, z0), (x_tip, -ybf, z1)) for z0, z1 in cells(zf)]

    off = q["bolt_offset"]
    bolts, spiders = [], []
    for y in rows:
        for z in (-g / 2.0, g / 2.0):
            a, b = (xp + off, y, z), (x_face - off, y, z)
            bolts.append(m.line(a, b))
            spiders += [(m.p(*a), GROUPS["plate"]), (m.p(*b), GROUPS["col_contact"])]

    wl = Welds(m, fine, GROUPS["weld_strip"])
    if weld_s:
        for z, side in ((-B / 2.0, "left"), (B / 2.0, "right")):
            wl.strip("support_plate_edge_" + side, [(xp, y, z) for y in yp], [(x_face, y, z) for y in yp])
    if weld_b:
        d16 = (q.get("weld_sixteenths") or {}).get("beam")
        # Fillets both sides of the web: total throat 2 x 0.707 w.
        wl.direct("plate_to_beam_web", [(xp, y, 0.0) for y in yp], 2 * 0.7071 * d16 / 16.0 if d16 else None)
    wt = 1 if weld_b else 0                # beam web corners on the plate get their own nodes (tag 1)

    for y0, y1 in cells(yp):
        for z0, z1 in cells(zp):
            m.surf([(xp, y0, z0), (xp, y1, z0), (xp, y1, z1), (xp, y0, z1)], GROUPS["plate"], fine, mapped=True)
    xs_b = unique_sorted([xp, tp, x_tip] + ([ct] if y_cope is not None else []))
    for x0, x1 in cells(xs_b):
        coped = y_cope is not None and x1 <= ct + 1e-6
        for y0, y1 in cells(yw):
            if coped and y0 >= y_cope - 1e-6:
                continue
            m.surf([(x0, y0, 0.0, wt if x0 == xp else 0), (x1, y0, 0.0, 0), (x1, y1, 0.0, 0),
                    (x0, y1, 0.0, wt if x0 == xp else 0)], GROUPS["beam_web"], fine)
    for yf in (ybf, -ybf):
        x0 = ct if (y_cope is not None and yf > 0) else tp
        for xa, xb in cells([x for x in xs_b if x >= x0 - 1e-6]):
            for z0, z1 in cells(zf):
                m.surf([(xa, yf, z0), (xb, yf, z0), (xb, yf, z1), (xa, yf, z1)], GROUPS["beam_flange"], fine)

    m.material_elastic(1)
    for name, t in (("sup_flange", sup["tf"]), ("sup_web", sup["tw"]), ("col_contact", contact_t(q, sup)),
                    ("plate", tp), ("beam_flange", tfb), ("beam_web", tw)):
        # Spring welds: the part on the far side of the weld keeps its own weld-root nodes (DOMAIN, meshed last):
        # plate + beam for the support weld, the beam for the beam-web weld.
        sep = name.startswith("beam") if weld_b else (weld_s and not name.startswith(("sup", "col")))
        m.shell_group(GROUPS[name], t, ncoincide="DOMAIN" if sep else "ALL")
    if weld_s:
        m.shell_group(GROUPS["weld_strip"], tp, ncoincide="DOMAIN")

    if bolts:
        m.bolt_beams(GROUPS["bolts"], 1, dia, bolts, orient=(0.0, 0.0, 1.0))
    for master, grp in spiders:
        m.spider(master, grp, round(dia / 2.0 + 0.175, 3))
    if q["contact"]:
        kc = q["k_contact"]
        # Non-coincident plate->flange nodes: springs act along the joining line, elongation positive.
        m.nonlinear_k(1, [(1.0, 1.0e-5 * kc), (0.0, 0.0), (-1.0, -kc)])
        m.propertyset(1, nk=1, area=True)
        m.spring_group(GROUPS["contact"], 1)
        m.elfaceset_group(1, GROUPS["plate"])
        m.elfaceset_group(2, GROUPS["col_contact"])
        m.spring_elfacesets(GROUPS["contact"], [(1, 1, 1, 2, 1, 1)])
    if wl.items:
        wl.emit(q["k_weld"], q["k_weld_rot"]) if weld_s else wl.emit(1.0e5, 1.0e5)
    _LAST["welds"] = wl.names
    m.fix_lines(fixed)

    x_infl = {"support": 0.0, "weld": tp, "tip": x_tip}[q["basis"]]
    couple = V * (x_tip - x_infl) / (2.0 * ybf) / bf
    loads = [(-V / (2.0 * ybf), tip_web, 13)]
    if couple:
        loads += [(-couple, tip_top, 11), (couple, tip_bot, 11)]
    m.line_loads(loads)
    if q["contact"] or wl.items:
        m.ramp(q["steps"])

    info = {
        "groups": GROUPS, "bolt_rows": rows, "plate_y": y_pl, "welds": wl.info(),
        "expected": {"V_total": V, "bolt_shear_uniform": V / (2 * n) if rows else None,
                     "weld_shear_per_in_per_side": V / (2 * Lp)},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells; plate %.2f x %.2f x %.3f in." % (B, Lp, tp),
            ("Web-to-plate fillet welds = springs (k = 1e5 kip/in per node and direction, rotations tied) along "
             "the plate centre line." if weld_b else
             "Web-to-plate fillet welds = shared nodes along the plate centre line (x = tp/2)."),
            ("Plate welded to the support along both vertical edges (%.2f in each), weld strips + springs k = %g "
             "kip/in per node." % (Lp, q["k_weld"])) if weld_s else
            "Bolts: 1 beam element per bolt, plate -> column flange, washer spiders; no pretension.",
            ("Plate bears on the column flange: compression-only area springs %g kip/in^3." % q["k_contact"])
            if q["contact"] else "No plate-to-flange contact.",
            "Beam stub %.1f in, inflection at %s (x = %.2f in); column stub +/- %.1f in fixed." %
            (x_tip, q["basis"], x_infl, L),
        ],
    }
    return m, info


def plo(case):
    g = GROUPS
    return "\n".join([
        "FILEECHO OPTION=FILE FILE='post.plg'", "FILELOG OPTION=FILE FILE='post.plg'",
        "CONTROL PROMPT=NO", "FILELIST OPTION=FILE FILE='post.pls'",
        "LOADPORTHOLE CREATE '%s.por'" % case, "RESPRANGE LOAD-STEP TSTART=LATEST",
        "ZONEMAX ZONENAME=WHOLE_MODEL TYPE=MAXIMUM NUMBER=1 VARIABLES=X-REACTION_SUM Y-REACTION_SUM Z-REACTION_SUM",
        "ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T" % g["bolts"],
        "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["contact"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["plate"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["beam_web"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["col_contact"],
    ] + weld_plo_lines(_LAST["welds"]) + [
        "QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Bolt shear/axial (node 1; order bottom row first, -g/2 then +g/2; axial < 0 = tension) and contact."""
    import re
    out = {"bolt_shear": [], "bolt_axial": [], "contact_compression_total": 0.0, "peaks": {}}
    zone, var = None, None
    for s in pls.splitlines():
        m = re.search(r"(?:Listing for|Scanning for maximum in) zone (\w+)", s)
        if m:
            zone = m.group(1)
        m = re.match(r"\s*Variable (\S+):", s)
        if m:
            var = m.group(1)
        m = re.match(r"\s*Local node 1\s+(\S+)\s+(\S+)\s+(\S+)", s)
        if m and zone == "EG%d" % GROUPS["bolts"]:
            r, sv, t = (float(v) for v in m.groups())
            out["bolt_shear"].append(round((sv * sv + t * t) ** 0.5, 3))
            out["bolt_axial"].append(round(r, 3))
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
