"""Family: double clip angle, all bolted, beam to column flange (RCSA Bentley.AISC.CAngleBCF).

Two angles (beam leg against each side of the beam web, outstanding leg against the column flange),
bolted to both. Local frame: x along the beam from the column flange face, y up, z across the beam web
(web mid-surface at z = 0). Written with y (vertical) along global Z.
"""
from aui import AuiModel, cells, unique_sorted
from sections import lookup
from supports import support_face, contact_t, beam_cope, support_section
from welds import Welds, forces as weld_forces, plo_lines as weld_plo_lines

# Beam legs are 2 zl apart (< spider radius): keep them in separate groups.
GROUPS = {"sup_flange": 1, "sup_web": 2, "col_contact": 3, "angle_left": 4, "angle_right": 5, "angle_out": 6,
          "beam_flange": 7, "beam_web": 8, "bolts_beam": 9, "bolts_support": 10, "contact": 11, "weld_strip": 12}

DEFAULTS = {
    "setback": 0.5,
    "stub_length": 36.0,
    "support_half_length": 36.0,
    "basis": "bolts",         # inflection at the beam-side bolt line (default), "support" (column face) or "tip"
    "mesh_fine": 0.5,
    "mesh_coarse": 1.0,
    "bolt_offset": 0.05,
    "contact": True,          # compression-only springs outstanding legs -> column flange
    "k_contact": 10000.0,     # kip/in^3
    "steps": 10,
    "k_weld": 1.0e4,          # kip/in per weld node and direction (welded legs)
    "k_weld_rot": 1.0e3,      # kip-in/rad per weld node (ties the 6-DOF weld-strip rotations)
}

_LAST = {"welds": []}         # weld names of the last build (read by plo; validate.py restores them for summarize)


def _rows(n, s, lev, y_top):
    return [y_top - lev - i * s for i in range(n)][::-1]


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    sup_key = "girder" if q.get("support") == "girder" else "column"
    bm, sup = lookup(q["beam"]["section"], sections_dir), support_section(lookup(q[sup_key]["section"], sections_dir))
    ang = lookup(q["angle"]["section"], sections_dir)
    bb, bs, V = q.get("bolts_beam"), q.get("bolts_support"), float(q["load"]["V"])
    weld_b, weld_s = q.get("beam_side") == "welded", q.get("support_side") == "welded"
    ta = ang["t"]
    long_leg, short_leg = max(ang["a"], ang["b"]), min(ang["a"], ang["b"])
    leg_b, leg_s = (short_leg, long_leg) if q["angle"].get("short_leg_on_beam", True) else (long_leg, short_leg)
    La = q["angle"]["length"]

    ybf, bf, tw, tfb = (bm["d"] - bm["tf"]) / 2.0, bm["bf"], bm["tw"], bm["tf"]
    zl = tw / 2.0 + ta / 2.0                      # beam-leg mid-surfaces at z = +/- zl
    xh = ta / 2.0                                 # outstanding-leg mid-surface (heel) at x = ta/2
    x_toe, z_toe = leg_b, tw / 2.0 + leg_s
    x_bb = None if weld_b else leg_b - bb["leh"]  # beam-side bolt line (Leh measured from the angle toe)
    z_sb = tw / 2.0 + leg_s - (leg_s / 2.0 if weld_s else bs["leh"])   # support-side bolt lines at z = +/- z_sb
    x_b0, x_tip = (q["setback"] if q["setback"] >= 0.25 else 0.5), q["stub_length"]
    if not weld_b and x_bb - x_b0 < 0.5:
        raise ValueError("Beam-side bolts too close to the beam end")
    if weld_b and x_toe - x_b0 < 1.0:
        raise ValueError("Beam leg too short past the beam end for the welds")

    y_top = bm["d"] / 2.0 - q["angle"]["dtop"] if q["angle"].get("dtop") is not None else La / 2.0
    y_ang = [y_top - La, y_top]
    rb = [] if weld_b else _rows(int(bb["n"]), bb["pitch"], bb["lev"], y_top)
    rs = [] if weld_s else _rows(int(bs["n"]), bs["pitch"], bs["lev"], y_top)
    if y_ang[1] > ybf - tfb / 2.0 or y_ang[0] < -ybf + tfb / 2.0:
        raise ValueError("Angles do not fit between the beam flanges")

    m = AuiModel("RCSA DA %s %s to %s V=%g kip" % ({"column_web": "BCW", "girder": "BG"}.get(q.get("support"), "BCF"),
                                                 q["beam"]["section"], q[sup_key]["section"], V),
                 default_mesh=q["mesh_fine"] if (weld_b or weld_s) else q["mesh_coarse"])
    fine, coarse, L = q["mesh_fine"], q["mesh_coarse"], q["support_half_length"]
    ya = unique_sorted(y_ang + rb + rs)
    x_face, fixed = support_face(m, q, sup, unique_sorted([-L, L] + ya), y_ang,
                                 [[zl, z_sb, z_toe], [-z_toe, -z_sb, -zl]], fine, coarse, L, beam_bf=bf,
                                 beam_d=bm["d"])
    y_cope, ct = beam_cope(q, sup, bm["d"], x_b0)
    if y_cope is not None and y_ang[1] > y_cope:
        raise ValueError("Angles extend above the cope")

    yw = unique_sorted([-ybf, ybf] + ya + ([y_cope] if y_cope is not None else []))
    zf = [-bf / 2.0, 0.0, bf / 2.0]
    tip_web = [m.line((x_tip, y0, 0.0), (x_tip, y1, 0.0)) for y0, y1 in cells(yw)]
    tip_top = [m.line((x_tip, ybf, z0), (x_tip, ybf, z1)) for z0, z1 in cells(zf)]
    tip_bot = [m.line((x_tip, -ybf, z0), (x_tip, -ybf, z1)) for z0, z1 in cells(zf)]

    off = q["bolt_offset"]
    bolts_beam, bolts_sup, spiders = [], [], []
    for y in rb:
        a, b, c = (x_bb, y, -zl + off), (x_bb, y, off), (x_bb, y, zl - off)
        bolts_beam += [m.line(a, b), m.line(b, c)]
        spiders += [(m.p(*a), GROUPS["angle_left"]), (m.p(*b), GROUPS["beam_web"]), (m.p(*c), GROUPS["angle_right"])]
    for y in rs:
        for sgn in (-1, 1):
            d, e = (xh + off, y, sgn * z_sb), (x_face - off, y, sgn * z_sb)
            bolts_sup.append(m.line(d, e))
            spiders += [(m.p(*d), GROUPS["angle_out"]), (m.p(*e), GROUPS["col_contact"])]

    # Welds (welds.py): angles + strips mesh last (DOMAIN).
    wl = Welds(m, fine, GROUPS["weld_strip"])
    strip = wl.strip

    x_leg = [xh, x_bb, x_toe] if not weld_b else [xh, x_b0, x_toe]
    if weld_b:
        yl = [y for y in ya if y_ang[0] - 1e-6 <= y <= y_ang[1] + 1e-6]
        xr = [x_b0, x_toe]
        for sgn, side in ((-1, "left"), (1, "right")):
            strip("beam_toe_" + side, [(x_toe, y, sgn * zl) for y in yl], [(x_toe, y, 0.0) for y in yl])
            for yy, end in ((y_ang[1], "top"), (y_ang[0], "bottom")):
                strip("beam_return_%s_%s" % (end, side), [(x, yy, sgn * zl) for x in xr], [(x, yy, 0.0) for x in xr])
    if weld_s:
        yl = [y for y in ya if y_ang[0] - 1e-6 <= y <= y_ang[1] + 1e-6]
        for sgn, side in ((-1, "left"), (1, "right")):
            strip("support_toe_" + side, [(xh, y, sgn * z_toe) for y in yl], [(x_face, y, sgn * z_toe) for y in yl])

    # Angles: beam legs (planes z = +/- zl) and outstanding legs (plane x = xh), sharing the heel line.
    for sgn, grp in ((-1, "angle_left"), (1, "angle_right")):
        for x0, x1 in cells(x_leg):
            for y0, y1 in cells(ya):
                z = sgn * zl
                m.surf([(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)], GROUPS[grp], fine)
        for z0, z1 in cells([zl, z_sb, z_toe]):
            for y0, y1 in cells(ya):
                za, zb = sgn * z0, sgn * z1
                m.surf([(xh, y0, za), (xh, y0, zb), (xh, y1, zb), (xh, y1, za)], GROUPS["angle_out"], fine,
                       mapped=True)

    x_web = [x_b0, x_bb, x_tip] if not weld_b else [x_b0, x_toe, x_tip]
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
    nc_ang = "DOMAIN" if wl.items else "ALL"
    for name, t in (("sup_flange", sup["tf"]), ("sup_web", sup["tw"]), ("col_contact", contact_t(q, sup)),
                    ("angle_left", ta), ("angle_right", ta), ("angle_out", ta), ("beam_flange", tfb), ("beam_web", tw)):
        m.shell_group(GROUPS[name], t, ncoincide=nc_ang if name.startswith("angle") else "ALL")
    if wl.items:
        m.shell_group(GROUPS["weld_strip"], ta, ncoincide="DOMAIN")

    if bolts_beam:
        m.bolt_beams(GROUPS["bolts_beam"], 1, bb["dia"], bolts_beam, orient=(0.0, 0.0, 1.0))
    if bolts_sup:
        m.bolt_beams(GROUPS["bolts_support"], 1, bs["dia"], bolts_sup, orient=(0.0, 0.0, 1.0))
    for master, grp in spiders:
        dia = bs["dia"] if grp in (GROUPS["col_contact"], GROUPS["angle_out"]) else bb["dia"]
        m.spider(master, grp, round(dia / 2.0 + 0.175, 3))
    if q["contact"]:
        kc = q["k_contact"]
        # Non-coincident leg->flange nodes: springs act along the joining line, elongation positive.
        m.nonlinear_k(1, [(1.0, 1.0e-5 * kc), (0.0, 0.0), (-1.0, -kc)])
        m.propertyset(1, nk=1, area=True)
        m.spring_group(GROUPS["contact"], 1)
        m.elfaceset_group(1, GROUPS["angle_out"])
        m.elfaceset_group(2, GROUPS["col_contact"])
        m.spring_elfacesets(GROUPS["contact"], [(1, 1, 1, 2, 1, 1)])
    if wl.items:
        wl.emit(q["k_weld"], q["k_weld_rot"])
    _LAST["welds"] = wl.names
    m.fix_lines(fixed)

    x_conn = x_toe if weld_b else x_bb
    x_infl = {"bolts": x_conn, "support": 0.0, "tip": x_tip}[q["basis"]]
    couple = V * (x_tip - x_infl) / (2.0 * ybf) / bf
    loads = [(-V / (2.0 * ybf), tip_web, 13)]
    if couple:
        loads += [(-couple, tip_top, 11), (couple, tip_bot, 11)]
    m.line_loads(loads)
    if q["contact"] or wl.items:
        m.ramp(q["steps"])

    info = {
        "groups": GROUPS, "beam_bolt_rows": rb, "support_bolt_rows": rs, "x_beam_bolts": x_bb,
        "z_support_bolts": z_sb, "angle": {"t": ta, "leg_beam": leg_b, "leg_support": leg_s, "length": La},
        "welds": wl.info(),
        "expected": {"V_total": V,
                     "beam_bolt_per_plane_uniform": V / (2 * len(rb)) if rb else None,
                     "support_bolt_uniform": V / (2 * len(rs)) if rs else None,
                     "beam_weld_uniform_kip_per_in": V / (2 * (La + 2 * (x_toe - x_b0))) if weld_b else None,
                     "support_weld_uniform_kip_per_in": V / (2 * La) if weld_s else None},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells.",
            ("Beam legs welded to the web: C welds (toe %.2f in + returns %.2f in from the beam end), "
             "weld strips + springs k = %g kip/in per node." % (La, x_toe - x_b0, q["k_weld"])) if weld_b else
            "Beam-side bolts: 2 beam elements per bolt (left plane, right plane) with washer spiders on each ply.",
            ("Outstanding legs welded to the support along their toes (%.2f in each, no top return), weld strips + "
             "springs k = %g kip/in per node." % (La, q["k_weld"])) if weld_s else
            "Support-side bolts: 1 beam element per bolt, angle leg -> column flange.",
            ("Outstanding legs bear on the column flange: compression-only area springs %g kip/in^3."
             % q["k_contact"]) if q["contact"] else
            "No leg-to-flange contact (the legs may overlap the flange in the deformed shape).",
            "Beam stub %.1f in, inflection at %s (x = %.2f in); %s stub +/- %.1f in fixed." %
            (x_tip, q["basis"], x_infl, sup_key, L),
        ] + (["Beam top cope %.2f x %.2f in (depth x length)." % (bm["d"] / 2.0 - y_cope, ct)]
             if y_cope is not None else []),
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
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["angle_left"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["angle_out"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["beam_web"],
    ] + weld_plo_lines(_LAST["welds"]) + [
        "QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Beam-side shear per shear plane and support-side bolt shear/tension (node 1 of each element)."""
    import re
    out = {"beam_bolt_plane_shear": [], "support_bolt_shear": [], "support_bolt_axial": [],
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
                out["beam_bolt_plane_shear"].append(round((sv * sv + t * t) ** 0.5, 3))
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
