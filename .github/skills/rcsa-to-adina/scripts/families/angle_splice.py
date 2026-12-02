"""Family: four-angle shear beam splice, all bolted (RCSA Bentley.AISC.BS4AnglesBS).

Each beam end has a pair of angles (beam leg on each side of the web); the outstanding legs of the left
pair are bolted back-to-back to those of the right pair. Full model of both sides (the joint is only
antisymmetric): left stub end fixed, right stub end loaded with V and a flange couple so that M = 0 at the
splice line. Local frame: x along the beams from the faying plane (x = 0), y up, z across the web.
Written with y (vertical) along global Z.
"""
from aui import AuiModel, cells, unique_sorted
from sections import lookup

GROUPS = {"angle_ln": 1, "angle_lp": 2, "out_l": 3, "web_l": 4, "flange_l": 5,
          "angle_rn": 6, "angle_rp": 7, "out_r": 8, "web_r": 9, "flange_r": 10,
          "bolts_l": 11, "bolts_r": 12, "bolts_out": 13, "contact": 14}

DEFAULTS = {
    "setback": 0.0,
    "stub_length": 24.0,
    "mesh_fine": 0.5,
    "bolt_offset": 0.05,
    "contact": True,          # compression-only springs between the outstanding legs
    "k_contact": 10000.0,     # kip/in^3
    "steps": 10,
}


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    bm, ang = lookup(q["beam"]["section"], sections_dir), lookup(q["angle"]["section"], sections_dir)
    bb, bs, V = q["bolts_beam"], q["bolts_out"], float(q["load"]["V"])
    ta = ang["t"]
    long_leg, short_leg = max(ang["a"], ang["b"]), min(ang["a"], ang["b"])
    leg_b, leg_s = (short_leg, long_leg) if q["angle"].get("short_leg_on_beam", True) else (long_leg, short_leg)
    nb, ns = int(bb["n"]), int(bs["n"])
    La = q["angle"].get("length", max((nb - 1) * bb["pitch"] + 2 * bb["lev"], (ns - 1) * bs["pitch"] + 2 * bs["lev"]))

    ybf, bf, tw, tfb = (bm["d"] - bm["tf"]) / 2.0, bm["bf"], bm["tw"], bm["tf"]
    zl = tw / 2.0 + ta / 2.0                      # beam-leg mid-surfaces
    xh = ta / 2.0                                 # outstanding-leg mid-surfaces at x = +/- xh
    x_toe, z_toe = leg_b, tw / 2.0 + leg_s
    x_bb = leg_b - bb["leh"]                      # beam-side bolt line (Leh from the angle toe)
    z_sb = tw / 2.0 + leg_s - bs["leh"]           # outstanding-leg bolt lines at z = +/- z_sb
    x_b0, x_tip = max(q["setback"] / 2.0, 0.25), q["stub_length"]
    if x_bb - x_b0 < 0.5:
        raise ValueError("Beam-side bolts too close to the beam end")

    y_top = bm["d"] / 2.0 - q["angle"]["dtop"] if q["angle"].get("dtop") is not None else La / 2.0
    y_ang = [y_top - La, y_top]
    rb = [y_top - bb["lev"] - i * bb["pitch"] for i in range(nb)][::-1]
    rs = [y_top - bs["lev"] - i * bs["pitch"] for i in range(ns)][::-1]
    if y_ang[1] > ybf - tfb / 2.0 or y_ang[0] < -ybf + tfb / 2.0:
        raise ValueError("Angles do not fit between the beam flanges")

    m = AuiModel("RCSA 4A BS %s V=%g kip" % (q["beam"]["section"], V), default_mesh=q["mesh_fine"])
    fine, off = q["mesh_fine"], q["bolt_offset"]
    ya = unique_sorted(y_ang + rb + rs)
    yw = unique_sorted([-ybf, ybf] + ya)
    zf = [-bf / 2.0, 0.0, bf / 2.0]
    zo = [zl, z_sb, z_toe]

    spiders, bolts_side = [], {}
    for s, k in ((-1, "l"), (1, "r")):
        go, gw, gf = GROUPS["out_" + k], GROUPS["web_" + k], GROUPS["flange_" + k]
        gn, gp = GROUPS["angle_%sn" % k], GROUPS["angle_%sp" % k]
        for sg, grp in ((-1, gn), (1, gp)):
            for x0, x1 in cells([xh, x_bb, x_toe]):
                for y0, y1 in cells(ya):
                    z = sg * zl
                    m.surf([(s * x0, y0, z), (s * x1, y0, z), (s * x1, y1, z), (s * x0, y1, z)], grp, fine)
            for z0, z1 in cells(zo):
                for y0, y1 in cells(ya):
                    za, zb = sg * z0, sg * z1
                    m.surf([(s * xh, y0, za), (s * xh, y0, zb), (s * xh, y1, zb), (s * xh, y1, za)], go, fine,
                           mapped=True)
        for x0, x1 in cells([x_b0, x_bb, x_tip]):
            for y0, y1 in cells(yw):
                m.surf([(s * x0, y0, 0.0), (s * x1, y0, 0.0), (s * x1, y1, 0.0), (s * x0, y1, 0.0)], gw, fine)
            for yf in (ybf, -ybf):
                for z0, z1 in cells(zf):
                    m.surf([(s * x0, yf, z0), (s * x1, yf, z0), (s * x1, yf, z1), (s * x0, yf, z1)], gf, fine)
        lines = []
        for y in rb:
            a, b, c = (s * x_bb, y, -zl + off), (s * x_bb, y, off), (s * x_bb, y, zl - off)
            lines += [m.line(a, b), m.line(b, c)]
            spiders += [(m.p(*a), gn, bb["dia"]), (m.p(*b), gw, bb["dia"]), (m.p(*c), gp, bb["dia"])]
        bolts_side[k] = lines

    bolts_out = []
    for y in rs:
        for sg in (-1, 1):
            d, e = (-xh + off, y, sg * z_sb), (xh - off, y, sg * z_sb)
            bolts_out.append(m.line(d, e))
            spiders += [(m.p(*d), GROUPS["out_l"], bs["dia"]), (m.p(*e), GROUPS["out_r"], bs["dia"])]

    fixed = [m.line((-x_tip, y0, 0.0), (-x_tip, y1, 0.0)) for y0, y1 in cells(yw)]
    fixed += [m.line((-x_tip, yf, z0), (-x_tip, yf, z1)) for yf in (ybf, -ybf) for z0, z1 in cells(zf)]
    tip_web = [m.line((x_tip, y0, 0.0), (x_tip, y1, 0.0)) for y0, y1 in cells(yw)]
    tip_top = [m.line((x_tip, ybf, z0), (x_tip, ybf, z1)) for z0, z1 in cells(zf)]
    tip_bot = [m.line((x_tip, -ybf, z0), (x_tip, -ybf, z1)) for z0, z1 in cells(zf)]

    m.material_elastic(1)
    for k in ("l", "r"):
        for name, t in (("angle_%sn" % k, ta), ("angle_%sp" % k, ta), ("out_" + k, ta), ("web_" + k, tw),
                        ("flange_" + k, tfb)):
            m.shell_group(GROUPS[name], t)

    m.bolt_beams(GROUPS["bolts_l"], 1, bb["dia"], bolts_side["l"], orient=(0.0, 0.0, 1.0))
    m.bolt_beams(GROUPS["bolts_r"], 1, bb["dia"], bolts_side["r"], orient=(0.0, 0.0, 1.0))
    m.bolt_beams(GROUPS["bolts_out"], 1, bs["dia"], bolts_out, orient=(0.0, 0.0, 1.0))
    for master, grp, dia in spiders:
        m.spider(master, grp, round(dia / 2.0 + 0.175, 3))
    if q["contact"]:
        kc = q["k_contact"]
        m.nonlinear_k(1, [(1.0, 1.0e-5 * kc), (0.0, 0.0), (-1.0, -kc)])
        m.propertyset(1, nk=1, area=True)
        m.spring_group(GROUPS["contact"], 1)
        m.elfaceset_group(1, GROUPS["out_l"])
        m.elfaceset_group(2, GROUPS["out_r"])
        m.spring_elfacesets(GROUPS["contact"], [(1, 1, 1, 2, 1, 1)])
    m.fix_lines(fixed)

    couple = V * x_tip / (2.0 * ybf) / bf          # M = 0 at the splice line
    m.line_loads([(-V / (2.0 * ybf), tip_web, 13), (-couple, tip_top, 11), (couple, tip_bot, 11)])
    if q["contact"]:
        m.ramp(q["steps"])

    info = {
        "groups": GROUPS, "beam_bolt_rows": rb, "out_bolt_rows": rs, "x_beam_bolts": x_bb,
        "z_out_bolts": z_sb, "angle": {"t": ta, "leg_beam": leg_b, "leg_out": leg_s, "length": La},
        "expected": {"V_total": V, "beam_bolt_per_plane_uniform": V / (2 * nb),
                     "out_bolt_uniform": V / (2 * ns), "eccentricity_out_bolts": x_bb + xh},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells; both sides modelled (antisymmetric joint).",
            "Beam-side bolts: 2 beam elements per bolt (one per shear plane), washer spiders on each ply.",
            "Outstanding-leg bolts: 1 beam element per bolt through the two legs (single shear).",
            ("Outstanding legs bear on each other: compression-only area springs %g kip/in^3." % q["k_contact"])
            if q["contact"] else "No leg-to-leg contact.",
            "Stubs %.1f in each side; left end fixed, right end V with a flange couple (M = 0 at the splice); "
            "angle length %.2f in%s." % (x_tip, La, "" if "length" in q["angle"] else " = (n - 1) s + 2 Lev"),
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
        "ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T" % g["bolts_l"],
        "ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T" % g["bolts_r"],
        "ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T" % g["bolts_out"],
        "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["contact"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["out_r"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["angle_rp"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["web_r"],
        "QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Beam-side shear per plane (left, right), outstanding-leg bolt shear/axial (node 1 of each element)."""
    import re
    keys = {"EG%d" % GROUPS["bolts_l"]: "beam_bolt_plane_shear_left",
            "EG%d" % GROUPS["bolts_r"]: "beam_bolt_plane_shear_right",
            "EG%d" % GROUPS["bolts_out"]: "out_bolt_shear"}
    out = {k: [] for k in keys.values()}
    out.update({"out_bolt_axial": [], "contact_compression_total": 0.0, "peaks": {}})
    zone, var = None, None
    for s in pls.splitlines():
        m = re.search(r"(?:Listing for|Scanning for maximum in) zone (\w+)", s)
        if m:
            zone = m.group(1)
        m = re.match(r"\s*Variable (\S+):", s)
        if m:
            var = m.group(1)
        m = re.match(r"\s*Local node 1\s+(\S+)\s+(\S+)\s+(\S+)", s)
        if m and zone in keys:
            r, sv, t = (float(v) for v in m.groups())
            out[keys[zone]].append(round((sv * sv + t * t) ** 0.5, 3))
            if keys[zone] == "out_bolt_shear":
                out["out_bolt_axial"].append(round(r, 3))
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
    return out
