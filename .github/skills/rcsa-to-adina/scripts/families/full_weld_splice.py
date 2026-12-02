"""Family: fully welded beam splice through an intermediate plate (RCSA Bentley.AISC.FullyDWBeamSplice).

Two prismatic W stubs welded to both faces of a plate (mid-surfaces meet at the plate plane x = 0). The left
stub shares nodes with the plate; the right stub is joined by stiff weld springs (SPRING LINES-EDGES on the
flange and web weld lines) so the weld forces are output. Left end fixed, right end P, V and a flange couple
giving M at the splice. Local frame: x along the beams, y up, z across. Written with y along global Z.
"""
from aui import AuiModel, cells, unique_sorted
from sections import lookup

GROUPS = {"plate": 1, "flange_l": 2, "web_l": 3, "flange_r": 4, "web_r": 5,
          "weld_x": 6, "weld_z": 7, "weld_v": 8, "weld_rot": 9}
DOF = {"x": 1, "z": 2, "v": 3}

DEFAULTS = {
    "mesh_fine": 0.5,
    "k_weld": 1.0e5,     # kip/in per weld node and direction
    "k_rot": 1.0e5,      # kip-in/rad per weld node (rigid weld rotations)
}


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    bm = lookup(q["beam"]["section"], sections_dir)
    ld, pl = q["load"], q.get("plate", {})
    P, V, M = float(ld.get("P", 0.0)), float(ld.get("V", 0.0)), float(ld.get("M", 0.0))  # M + = bottom in tension
    d, bf, tw, tf = bm["d"], bm["bf"], bm["tw"], bm["tf"]
    ybf, zbf = (d - tf) / 2.0, bf / 2.0
    yp, zp = pl.get("height", d) / 2.0, pl.get("width", bf) / 2.0
    tp = pl.get("t", 1.0)
    if yp < ybf or zp < zbf:
        raise ValueError("Plate smaller than the beam section")
    L = M / V if V > 0 and 1.5 * d <= M / V <= 120.0 else 2.0 * d
    couple = (M - V * L) / (2.0 * ybf)

    m = AuiModel("RCSA FW BS %s P=%g V=%g M=%g" % (q["beam"]["section"], P, V, M / 12.0),
                 default_mesh=q["mesh_fine"])
    h = q["mesh_fine"]

    def nd(a, b):
        ln = sum((u - v) ** 2 for u, v in zip(a, b)) ** 0.5
        return max(2, 2 * int(round(ln / (2.0 * h))))

    def rect(c, grp, tag=0):
        # Every edge gets an even NDIV from its length: opposite edges match and mapped meshes conform.
        for a, b in zip(c, c[1:] + c[:1]):
            m.line(a, b, nd(a, b), tag)
        m.surf(c, GROUPS[grp], tag=tag, mapped=True)

    # Weld lines first (same orientation on both sides).
    weld = [((0.0, yy, za), (0.0, yy, zb)) for yy in (ybf, -ybf) for za, zb in ((-zbf, 0.0), (0.0, zbf))]
    weld += [((0.0, -ybf, 0.0), (0.0, 0.0, 0.0)), ((0.0, 0.0, 0.0), (0.0, ybf, 0.0))]
    pairs = [(m.line(a, b, nd(a, b), 0), m.line(a, b, nd(a, b), 1)) for a, b in weld]

    ys = unique_sorted([-yp, -ybf, 0.0, ybf, yp])
    zs = unique_sorted([-zp, -zbf, 0.0, zbf, zp])
    for y0, y1 in cells(ys):
        for z0, z1 in cells(zs):
            rect([(0.0, y0, z0), (0.0, y1, z0), (0.0, y1, z1), (0.0, y0, z1)], "plate")
    for s, k, tag in ((-1, "l", 0), (1, "r", 1)):
        x1 = s * L
        for yy in (ybf, -ybf):
            for z0, z1 in ((-zbf, 0.0), (0.0, zbf)):
                rect([(0.0, yy, z0), (x1, yy, z0), (x1, yy, z1), (0.0, yy, z1)], "flange_" + k, tag)
        for y0, y1 in ((-ybf, 0.0), (0.0, ybf)):
            rect([(0.0, y0, 0.0), (x1, y0, 0.0), (x1, y1, 0.0), (0.0, y1, 0.0)], "web_" + k, tag)

    def tip(x, tag):
        top = [m.line((x, ybf, za), (x, ybf, zb), tag=tag) for za, zb in ((-zbf, 0.0), (0.0, zbf))]
        bot = [m.line((x, -ybf, za), (x, -ybf, zb), tag=tag) for za, zb in ((-zbf, 0.0), (0.0, zbf))]
        web = [m.line((x, ya, 0.0), (x, yb, 0.0), tag=tag) for ya, yb in ((-ybf, 0.0), (0.0, ybf))]
        return top, bot, web

    fixed = sum(tip(-L, 0), [])
    tip_top, tip_bot, tip_web = tip(L, 1)

    m.material_elastic(1)
    m.shell_group(GROUPS["plate"], tp)
    m.shell_group(GROUPS["flange_l"], tf)
    m.shell_group(GROUPS["web_l"], tw)
    m.shell_group(GROUPS["flange_r"], tf, ncoincide="DOMAIN")
    m.shell_group(GROUPS["web_r"], tw, ncoincide="DOMAIN")

    kw = q["k_weld"]
    # Linear-symmetric curve: linear spring groups give no ELASTIC_FORCE output.
    m.nonlinear_k(1, [(-1.0, -kw), (0.0, 0.0), (1.0, kw)])
    m.propertyset(1, nk=1)
    m.propertyset(2, k=q["k_rot"])
    for comp, dof in DOF.items():
        m.spring_group(GROUPS["weld_" + comp], 1)
        m.spring_lines(GROUPS["weld_" + comp], [(i, a, dof, b, dof, 1) for i, (a, b) in enumerate(pairs, start=1)])
    m.spring_group(GROUPS["weld_rot"], 2)
    m.spring_lines(GROUPS["weld_rot"], [(3 * i + j + 1, a, r, b, r, 2) for i, (a, b) in enumerate(pairs)
                                        for j, r in enumerate((4, 5, 6))])
    m.fix_lines(fixed)

    area = 2 * bf * tf + 2 * ybf * tw
    loads = []
    if abs(V) > 1e-9:
        loads.append((V / (2.0 * ybf), tip_web, 13))
    if abs(P) > 1e-9:
        loads += [(P / area * tf, tip_top + tip_bot, 11), (P / area * tw, tip_web, 11)]
    if abs(couple) > 1e-9:
        loads += [(-couple / bf, tip_top, 11), (couple / bf, tip_bot, 11)]
    m.line_loads(loads)

    af = bf * tf
    info = {
        "groups": GROUPS, "stub_length": L, "tip_couple_force": couple,
        "expected": {"P": P, "V_total": V, "M_splice": M,
                     "flange_force_bottom": M / (d - tf) + P * af / area,
                     "flange_force_top": -M / (d - tf) + P * af / area,
                     "rcsa_style_flange_force": abs(M) / (d - tf) + P / 2.0},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells; plate %.3f in thick, %.2f x %.2f in%s; beam and "
            "plate mid-surfaces meet at x = 0 (plate thickness offsets ignored)." %
            (tp, 2 * zp, 2 * yp, "" if "height" in pl else " (d x bf)"),
            "Left weld = shared nodes; right welds = springs k = %g kip/in per node and direction, rotations "
            "tied (k = %g kip-in/rad)." % (kw, q["k_rot"]),
            "Stubs %.1f in each side; left end fixed; right end: V on the web, P by area%s." %
            (L, "" if abs(couple) < 1e-9 else ", flange couple"),
        ],
    }
    return m, info


def plo(case):
    g = GROUPS
    lines = ["FILEECHO OPTION=FILE FILE='post.plg'", "FILELOG OPTION=FILE FILE='post.plg'",
             "CONTROL PROMPT=NO", "FILELIST OPTION=FILE FILE='post.pls'",
             "LOADPORTHOLE CREATE '%s.por'" % case, "RESPRANGE LOAD-STEP TSTART=LATEST",
             "ZONEMAX ZONENAME=WHOLE_MODEL TYPE=MAXIMUM NUMBER=1 VARIABLES=X-REACTION_SUM Y-REACTION_SUM "
             "Z-REACTION_SUM"]
    for k in ("weld_x", "weld_z", "weld_v"):
        lines.append("ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE Y-COORDINATE Z-COORDINATE" % g[k])
    for k in ("plate", "flange_r", "web_r"):
        lines.append("ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g[k])
    return "\n".join(lines + ["QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Weld forces on the right beam (spring force = k (u_beam - u_plate)): axial per flange and web, vertical
    shear, and the largest axial spring force per flange / vertical per web node."""
    import re
    names = {"EG%d" % GROUPS[k]: k for k in ("weld_x", "weld_z", "weld_v")}
    rows = {k: [] for k in names.values()}
    out = {"peaks": {}}
    zone, var = None, None
    for s in pls.splitlines():
        mm = re.search(r"(?:Listing for|Scanning for maximum in) zone (\w+)", s)
        if mm:
            zone = mm.group(1)
        mm = re.match(r"\s*Variable (\S+):", s)
        if mm:
            var = mm.group(1)
        mm = re.match(r"\s*Int point 1\s+(-?\d\.\d+E[+-]\d+)\s+(-?\d\.\d+E[+-]\d+)\s+(-?\d\.\d+E[+-]\d+)", s)
        if mm and zone in names:
            rows[names[zone]].append(tuple(float(v) for v in mm.groups()))
        mm = re.match(r"\s*(-?\d\.\d+E[+-]\d+), time", s)
        if mm and var:
            if var.endswith("REACTION_SUM"):
                out[var] = round(float(mm.group(1)), 3)
            else:
                out["peaks"].setdefault("%s %s" % (zone, var), float(mm.group(1)))
    zmax = max((abs(r[2]) for r in rows["weld_x"]), default=0.0)
    e = 1e-3
    top = [f for f, _, z in rows["weld_x"] if z > zmax - e]
    bot = [f for f, _, z in rows["weld_x"] if z < -zmax + e]
    web = [f for f, y, z in rows["weld_x"] if abs(z) < zmax - e]
    out["weld_axial"] = {"top_flange": round(sum(top), 2), "bottom_flange": round(sum(bot), 2),
                         "web": round(sum(web), 2), "total": round(sum(f for f, _, _ in rows["weld_x"]), 2)}
    out["weld_shear_vertical"] = round(sum(f for f, _, _ in rows["weld_v"]), 2)
    out["weld_lateral"] = round(sum(f for f, _, _ in rows["weld_z"]), 3)
    out["max_node_axial"] = {"top_flange": round(min(top, default=0.0), 2), "bottom_flange": round(max(bot, default=0.0), 2)}
    out["max_node_vertical"] = round(max((abs(f) for f, _, _ in rows["weld_v"]), default=0.0), 2)
    out["n_springs"] = {k: len(v) for k, v in rows.items()}
    return out
