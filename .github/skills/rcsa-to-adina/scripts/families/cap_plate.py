"""Family: column cap plate, beam bolted on top (RCSA Bentley.AISC.CapPlateCC, bolts outside the flanges).

Cap plate welded on the column top (shared nodes), beam bottom flange bearing on the plate (compression-only
area springs) and bolted to it with 2 bolts at pf beyond each column flange. Column `Longitudinal`
(column web in the beam plane). The beam stub ends are fixed and the column forces (P, M33, V) are applied at
the column bottom. Local frame: x along the beam, y up (cap-plate mid-surface at y = 0), z across. Written with
y along global Z.
"""
from aui import AuiModel, cells, unique_sorted
from sections import lookup

GROUPS = {"col_flange": 1, "col_web": 2, "cap": 3, "beam_bearing": 4, "beam_flange": 5, "beam_web": 6,
          "bolts": 7, "contact": 8}

DEFAULTS = {
    "beam_half_length": 24.0,
    "column_length": 24.0,
    "mesh_fine": 0.5,
    "mesh_coarse": 1.0,
    "bolt_offset": 0.05,
    "k_contact": 10000.0,     # kip/in^3
    "steps": 10,
}


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    bm, col = lookup(q["beam"]["section"], sections_dir), lookup(q["column"]["section"], sections_dir)
    cp, bo, ld = q["cap"], q["bolts"], q["load"]
    P, M, V = float(ld.get("P", 0.0)), float(ld.get("M", 0.0)), float(ld.get("V", 0.0))
    off, fine, coarse = q["bolt_offset"], q["mesh_fine"], q["mesh_coarse"]
    Lb, Lc = q["beam_half_length"], q["column_length"]

    tp = cp["t"]
    dc, bfc, tfc, twc = col["d"], col["bf"], col["tf"], col["tw"]
    db, bfb, tfb, twb = bm["d"], bm["bf"], bm["tf"], bm["tw"]
    xf = (dc - tfc) / 2.0                         # column flange mid-surfaces at x = +/- xf
    xb = dc / 2.0 + bo["pf"]                      # bolt lines (pf from the flange outer face)
    g, dia = bo["gage"], bo["dia"]
    Lp = cp.get("length", 2.0 * (xb + bo["leh"]))
    Bp = cp.get("width", max(bfc, g + 2.0 * bo["lev"]))
    if g / 2.0 >= bfb / 2.0:
        raise ValueError("Bolt gage wider than the beam flange")
    yb = tp / 2.0 + tfb / 2.0                     # beam bottom flange mid-surface
    yt = yb + db - tfb                            # beam top flange mid-surface

    zall = unique_sorted([0.0] + [s * v for s in (-1, 1) for v in (Bp / 2, bfc / 2, bfb / 2, g / 2)])
    zcap = [z for z in zall if abs(z) <= Bp / 2 + 1e-6]
    zcol = [z for z in zall if abs(z) <= bfc / 2 + 1e-6]
    zbf = [z for z in zall if abs(z) <= bfb / 2 + 1e-6]
    xcap = unique_sorted([-Lp / 2, -xb, -xf, xf, xb, Lp / 2])
    xbm = unique_sorted([-Lb, Lb] + xcap)

    m = AuiModel("RCSA CP CC %s on %s P=%g M=%g" % (q["beam"]["section"], q["column"]["section"], P, M),
                 default_mesh=coarse)
    for x0, x1 in cells(xcap):
        for z0, z1 in cells(zcap):
            m.surf([(x0, 0.0, z0), (x1, 0.0, z0), (x1, 0.0, z1), (x0, 0.0, z1)], GROUPS["cap"], fine, mapped=True)
    for xs in (-xf, xf):
        for z0, z1 in cells(zcol):
            m.surf([(xs, -Lc, z0), (xs, 0.0, z0), (xs, 0.0, z1), (xs, -Lc, z1)], GROUPS["col_flange"], fine)
    m.surf([(-xf, -Lc, 0.0), (xf, -Lc, 0.0), (xf, 0.0, 0.0), (-xf, 0.0, 0.0)], GROUPS["col_web"], fine)

    for x0, x1 in cells(xbm):
        over = -Lp / 2 - 1e-6 <= x0 and x1 <= Lp / 2 + 1e-6
        for z0, z1 in cells(zbf):
            brg = over and abs(z0) <= Bp / 2 + 1e-6 and abs(z1) <= Bp / 2 + 1e-6
            m.surf([(x0, yb, z0), (x1, yb, z0), (x1, yb, z1), (x0, yb, z1)],
                   GROUPS["beam_bearing"] if brg else GROUPS["beam_flange"], fine, mapped=brg)
            m.surf([(x0, yt, z0), (x1, yt, z0), (x1, yt, z1), (x0, yt, z1)], GROUPS["beam_flange"], fine)
        m.surf([(x0, yb, 0.0), (x1, yb, 0.0), (x1, yt, 0.0), (x0, yt, 0.0)], GROUPS["beam_web"], fine)

    fixed = []
    for xe in (-Lb, Lb):
        fixed += [m.line((xe, yy, z0), (xe, yy, z1)) for yy in (yb, yt) for z0, z1 in cells(zbf)]
        fixed.append(m.line((xe, yb, 0.0), (xe, yt, 0.0)))
    bot = {xs: [m.line((xs, -Lc, z0), (xs, -Lc, z1)) for z0, z1 in cells(zcol)] for xs in (-xf, xf)}
    bot_web = [m.line((-xf, -Lc, 0.0), (xf, -Lc, 0.0))]

    bolts, spiders = [], []
    for x in (-xb, xb):
        for z in (-g / 2, g / 2):
            a, b = (x, off, z), (x, yb - off, z)
            bolts.append(m.line(a, b))
            spiders += [(m.p(*a), GROUPS["cap"]), (m.p(*b), GROUPS["beam_bearing"])]

    m.material_elastic(1)
    for name, t in (("col_flange", tfc), ("col_web", twc), ("cap", tp), ("beam_bearing", tfb),
                    ("beam_flange", tfb), ("beam_web", twb)):
        m.shell_group(GROUPS[name], t)
    m.bolt_beams(GROUPS["bolts"], 1, dia, bolts, orient=(1.0, 0.0, 0.0))
    for master, grp in spiders:
        m.spider(master, grp, round(dia / 2.0 + 0.175, 3))
    kc = q["k_contact"]
    # Non-coincident face nodes: springs act along the joining line, elongation positive.
    m.nonlinear_k(1, [(1.0, 1.0e-5 * kc), (0.0, 0.0), (-1.0, -kc)])
    m.propertyset(1, nk=1, area=True)
    m.spring_group(GROUPS["contact"], 1)
    m.elfaceset_group(1, GROUPS["beam_bearing"])
    m.elfaceset_group(2, GROUPS["cap"])
    m.spring_elfacesets(GROUPS["contact"], [(1, 1, 3, 2, 3, 1)])
    m.fix_lines(fixed)

    # Column bottom (y = -Lc): P (< 0 = compression pushes up) on the flanges, M33 as a flange couple about the
    # cap plate (corrected for V * Lc), V along x on the web. M > 0 puts the +x flange in tension.
    arm = 2.0 * xf
    m_bot = M - V * Lc
    fp = -P / 2.0 / bfc
    fm = m_bot / arm / bfc
    loads = [(fp - fm, bot[xf], 13), (fp + fm, bot[-xf], 13)]
    if V:
        loads.append((V / arm, bot_web, 11))
    m.line_loads(loads)
    m.ramp(q["steps"])

    T = M / arm + P / 2.0
    info = {
        "groups": GROUPS, "cap": {"length": Lp, "width": Bp, "t": tp}, "bolt_x": xb,
        "expected": {"P": P, "M": M, "V": V, "flange_tension_M_over_arm_plus_P_over_2": T,
                     "flange_compression": -M / arm + P / 2.0, "bolt_tension_no_prying": max(T, 0.0) / 2.0},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells; cap plate %.2f x %.2f x %.3f in, welded to the column "
            "(shared nodes)." % (Lp, Bp, tp),
            "Beam bottom flange bears on the plate: compression-only area springs %g kip/in^3." % kc,
            "Bolts: 2 per side at %.3f in from the column centre, beam elements with spiders; no pretension." % xb,
            "Beam stub ends fixed at +/- %.1f in; column %.1f in long, loads at its bottom end; no beam stiffeners."
            % (Lb, Lc),
        ],
    }
    return m, info


def plo(case):
    g = GROUPS
    lines = ["FILEECHO OPTION=FILE FILE='post.plg'", "FILELOG OPTION=FILE FILE='post.plg'",
             "CONTROL PROMPT=NO", "FILELIST OPTION=FILE FILE='post.pls'",
             "LOADPORTHOLE CREATE '%s.por'" % case, "RESPRANGE LOAD-STEP TSTART=LATEST",
             "ZONEMAX ZONENAME=WHOLE_MODEL TYPE=MAXIMUM NUMBER=1 VARIABLES=X-REACTION_SUM Y-REACTION_SUM "
             "Z-REACTION_SUM",
             "ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T" % g["bolts"],
             "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["contact"]]
    for k in ("cap", "beam_bearing", "beam_web", "col_flange"):
        lines.append("ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g[k])
    return "\n".join(lines + ["QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Bolt axial (node 1; order -x side then +x side; < 0 = tension) and shear; bearing total; peaks."""
    import re
    out = {"bolt_axial": [], "bolt_shear": [], "bearing_total": 0.0, "peaks": {}}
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
            out["bolt_axial"].append(round(r, 3))
            out["bolt_shear"].append(round((sv * sv + t * t) ** 0.5, 3))
        m = re.match(r"\s*Int point 1\s+(-?\d\.\d+E[+-]\d+)", s)
        if m and zone == "EG%d" % GROUPS["contact"] and float(m.group(1)) < 0:
            out["bearing_total"] += float(m.group(1))
        m = re.match(r"\s*(-?\d\.\d+E[+-]\d+), time", s)
        if m and var:
            if var.endswith("REACTION_SUM"):
                out[var] = round(float(m.group(1)), 4)
            else:
                out["peaks"].setdefault("%s %s" % (zone, var), float(m.group(1)))
    out["bearing_total"] = round(out["bearing_total"], 2)
    return out
