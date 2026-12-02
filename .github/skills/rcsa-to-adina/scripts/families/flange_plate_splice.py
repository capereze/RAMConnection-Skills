"""Family: bolted flange-plated beam splice (RCSA Bentley.AISC.FPlatedBS).

Top and bottom splice plates on the outside of the flanges, bolted to both beams (nr rows x 2 bolts per
side). FPlatedBS designs moment + axial only (the web splice is a separate connection), so the webs are not
connected: the left stub end is fixed and the right stub end carries a pure couple. Local frame: x along the
beams (splice centre at x = 0), y up, z across. Written with y along global Z.
"""
from aui import AuiModel, cells, unique_sorted
from sections import lookup

GROUPS = {"plate_top": 4, "plate_bot": 5, "beam_flange": 6, "beam_web": 7, "bolts_top": 8, "bolts_bot": 9}

DEFAULTS = {
    "stub_length": 24.0,      # each member, from the splice centre
    "mesh_fine": 0.5,
    "mesh_coarse": 1.0,
    "bolt_offset": 0.05,
    "orientation": "beam",   # "beam" (member along global X) or "column" (along global Z, CSFPlatesCS)
    "gap": 0.5,              # column splice: gap between member ends (rows from the end: gap/2 + ef + i s)
}

# Local x = member axis, y = strong-axis depth, z = across the flanges.
ORIENT = {"beam": (lambda x, y, z: (x, -z, y), (1.0, 0.0, 0.0), 11),
          "column": (lambda x, y, z: (y, z, x), (0.0, 0.0, 1.0), 13)}


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    member = q.get("beam") or q["column"]
    bm = lookup(member["section"], sections_dir)
    pt, pb, bo = q["plate_top"], q["plate_bot"], q["bolts"]
    M, P = float(q["load"]["M"]), float(q["load"].get("P", 0.0))
    off, fine, Ls = q["bolt_offset"], q["mesh_fine"], q["stub_length"]
    to_global, orient, idirn = ORIENT[q["orientation"]]

    d, bf, tw, tfb = bm["d"], bm["bf"], bm["tw"], bm["tf"]
    ybf = (d - tfb) / 2.0
    n, s, g, dia, ef = int(bo["n"]), bo["pitch"], bo["gage"], bo["dia"], bo["ef"]

    plates = []
    for key, pl, sgn in (("top", pt, 1.0), ("bot", pb, -1.0)):
        if "lev" in pl:
            rows = [pl["length"] / 2.0 - pl["lev"] - i * s for i in range(n)]
        else:
            rows = [q["gap"] / 2.0 + ef + i * s for i in range(n)][::-1]
        plates.append((key, pl, sgn, sgn * (d / 2.0 + pl["t"] / 2.0), rows))
    x_end = min(min(r) for *_, r in plates) - ef          # member ends at +/- x_end (ef = end to inner bolt row)
    if x_end <= 0.0:
        raise ValueError("ef larger than the inner bolt row distance from the splice centre")
    if max(pt["length"], pb["length"]) / 2.0 >= Ls - 2.0:
        raise ValueError("Stub too short for the splice plates")
    if max(r for *_, rows in plates for r in rows) > min(pt["length"], pb["length"]) / 2.0 - 1.0:
        raise ValueError("Bolt rows do not fit in the plate length")

    label = "BS" if q["orientation"] == "beam" else "CS"
    m = AuiModel("RCSA FP %s %s M=%g P=%g" % (label, member["section"], M, P), to_global=to_global,
                 default_mesh=q["mesh_coarse"])
    zall = unique_sorted([0.0, -g / 2.0, g / 2.0, -bf / 2.0, bf / 2.0]
                         + [v * pl["width"] / 2.0 for pl in (pt, pb) for v in (-1, 1)])
    zfl = [z for z in zall if abs(z) <= bf / 2.0 + 1e-6]
    xr = unique_sorted([x_end, Ls] + [r for *_, rows in plates for r in rows] + [pt["length"] / 2.0, pb["length"] / 2.0])

    bolts = {"top": [], "bot": []}
    spiders = []
    for key, pl, sgn, yp, rows in plates:
        zp = [z for z in zall if abs(z) <= pl["width"] / 2.0 + 1e-6]
        xh = [x for x in xr if x <= pl["length"] / 2.0 + 1e-6]
        xp = unique_sorted([-x for x in xh] + xh)
        for x0, x1 in cells(xp):
            for z0, z1 in cells(zp):
                m.surf([(x0, yp, z0), (x1, yp, z0), (x1, yp, z1), (x0, yp, z1)], GROUPS["plate_" + key], fine)
        for x in [-r for r in rows] + rows:
            for z in (-g / 2.0, g / 2.0):
                a, b = (x, yp - sgn * off, z), (x, sgn * (ybf + off), z)
                bolts[key].append(m.line(a, b))
                spiders += [(m.p(*a), GROUPS["plate_" + key]), (m.p(*b), GROUPS["beam_flange"])]

    fixed, tip_top, tip_bot = [], [], []
    for side in (-1.0, 1.0):
        xs = [side * x for x in xr]
        for x0, x1 in cells(sorted(xs)):
            for yf in (-ybf, ybf):
                for z0, z1 in cells(zfl):
                    m.surf([(x0, yf, z0), (x1, yf, z0), (x1, yf, z1), (x0, yf, z1)], GROUPS["beam_flange"], fine)
            m.surf([(x0, -ybf, 0.0), (x1, -ybf, 0.0), (x1, ybf, 0.0), (x0, ybf, 0.0)], GROUPS["beam_web"], fine)
        xe = side * Ls
        ends = [m.line((xe, yf, z0), (xe, yf, z1)) for yf in (ybf, -ybf) for z0, z1 in cells(zfl)]
        if side < 0:
            fixed = ends + [m.line((xe, -ybf, 0.0), (xe, ybf, 0.0))]
        else:
            tip_top = ends[:len(zfl) - 1]
            tip_bot = ends[len(zfl) - 1:]

    m.material_elastic(1)
    for name, t in (("plate_top", pt["t"]), ("plate_bot", pb["t"]), ("beam_flange", tfb), ("beam_web", tw)):
        m.shell_group(GROUPS[name], t)
    for key in ("top", "bot"):
        m.bolt_beams(GROUPS["bolts_" + key], 1, dia, bolts[key], orient=orient)
    for master, grp in spiders:
        m.spider(master, grp, round(dia / 2.0 + 0.175, 3))
    m.fix_lines(fixed)

    # M < 0 puts the +y ("top") flange in tension: +x on the loaded end's +y flange; P split between flanges.
    f = -M / (2.0 * ybf) / bf
    fa = P / 2.0 / bf
    m.line_loads([(f + fa, tip_top, idirn), (-f + fa, tip_bot, idirn)])

    pf = abs(M) / d
    info = {
        "groups": GROUPS, "orientation": q["orientation"], "bolt_rows_x": plates[0][4], "member_end_x": x_end,
        "expected": {"M": M, "P": P, "flange_force_M_over_d": pf, "plate_force_M_over_d_plus_tp": abs(M) / (d + pt["t"]),
                     "tension_plate_force_M_over_d_plus_P_over_2": pf + P / 2.0,
                     "bolt_shear_uniform": pf / (2 * n)},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells; no plate-to-flange contact; gap %.2f in between "
            "member ends (no end bearing: the plates carry all of M and P)." % (2 * x_end),
            "Bolts: beam elements with washer spiders; no pretension, no hole clearance.",
            "Webs not spliced (separate RCSA connection); -x stub end fixed, +x stub end loaded by flange forces "
            "M = %g kip-in%s; stubs %.1f in from the splice centre." % (M, ", P = %g kip" % P if P else "", Ls),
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
    for k in ("bolts_top", "bolts_bot"):
        lines.append("ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T" % g[k])
    for k in ("plate_top", "plate_bot", "beam_flange"):
        lines.append("ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g[k])
    return "\n".join(lines + ["QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Bolt shears per plate (node 1): left side rows (outer first), then right side rows (outer first)."""
    from flange_plate import summarize as fp_summarize
    return fp_summarize(pls)
