"""Family: bolted web-plate column splice (RCSA Bentley.AISC.SPlateBSCS).

Web splice plate(s) bolted to both column webs (one row of nc bolts across the web per part), carrying the
column axial force and the shear V2 (strong axis); the flanges are not spliced by this connection. Column along
global Z: bottom stub end fixed, top stub end loaded with P (uniform stress), V2 on the web and a flange couple
so that M = 0 at the splice. Local frame: x = column axis (splice at x = 0), y = section depth (flanges at
y = +/- (d - tf)/2), z = across the flanges (web at z = 0).
"""
from aui import AuiModel, cells, unique_sorted
from sections import lookup

GROUPS = {"col_flange": 1, "col_web": 2, "plate_a": 4, "plate_b": 5, "bolts": 7}

DEFAULTS = {
    "stub_length": 30.0,
    "mesh_fine": 0.5,
    "mesh_coarse": 1.0,
    "bolt_offset": 0.05,
}


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    col = lookup(q["column"]["section"], sections_dir)
    pl, bo = q["plate"], q["bolts"]
    P, V = float(q["load"].get("P", 0.0)), float(q["load"].get("V", 0.0))
    off, fine, coarse, Ls = q["bolt_offset"], q["mesh_fine"], q["mesh_coarse"], q["stub_length"]

    d, bf, tf, tw = col["d"], col["bf"], col["tf"], col["tw"]
    yf = (d - tf) / 2.0
    tp, B, dbl = pl["t"], pl["length"], pl.get("double", False)
    n, g, lev, leh, ef, dia = int(bo["n"]), bo["gage"], bo["lev"], bo["leh"], bo["ef"], bo["dia"]
    W = 2.0 * leh + (n - 1) * g                                  # plate width across the web
    xr = B - lev                                                 # bolt row from the splice
    x_end = xr - ef                                              # column ends at +/- x_end
    yb = [(i - (n - 1) / 2.0) * g for i in range(n)]
    if W / 2.0 > yf - tf / 2.0:
        raise ValueError("Web plate wider than the clear web depth")
    if x_end <= 0.0:
        raise ValueError("ef larger than the bolt row distance from the splice")

    m = AuiModel("RCSA SP CS %s P=%g V=%g" % (q["column"]["section"], P, V),
                 to_global=lambda x, y, z: (y, z, x), default_mesh=coarse)
    ys = unique_sorted([-yf, yf, -W / 2.0, W / 2.0] + yb)
    xh = unique_sorted([x_end, xr, B, Ls])
    zf = [-bf / 2.0, 0.0, bf / 2.0]
    zp = tw / 2.0 + tp / 2.0

    fixed, top_fl, top_web = [], {}, []
    for side in (-1.0, 1.0):
        xs = sorted(side * x for x in xh)
        for x0, x1 in cells(xs):
            near = min(abs(x0), abs(x1)) < B + 1e-6
            sz = fine if near else None
            for y0, y1 in cells(ys):
                m.surf([(x0, y0, 0.0), (x1, y0, 0.0), (x1, y1, 0.0), (x0, y1, 0.0)], GROUPS["col_web"], sz)
            for yy in (-yf, yf):
                for z0, z1 in cells(zf):
                    m.surf([(x0, yy, z0), (x1, yy, z0), (x1, yy, z1), (x0, yy, z1)], GROUPS["col_flange"], sz)
        xe = side * Ls
        ends_fl = {yy: [m.line((xe, yy, z0), (xe, yy, z1)) for z0, z1 in cells(zf)] for yy in (-yf, yf)}
        ends_web = [m.line((xe, y0, 0.0), (xe, y1, 0.0)) for y0, y1 in cells(ys)]
        if side < 0:
            fixed = ends_fl[-yf] + ends_fl[yf] + ends_web
        else:
            top_fl, top_web = ends_fl, ends_web

    plates = [("plate_a", zp)] + ([("plate_b", -zp)] if dbl else [])
    xp = unique_sorted([-B, -xr, -x_end, x_end, xr, B])
    yp = [y for y in ys if abs(y) <= W / 2.0 + 1e-6]
    for grp, z in plates:
        for x0, x1 in cells(xp):
            for y0, y1 in cells(yp):
                m.surf([(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)], GROUPS[grp], fine)

    bolts, spiders = [], []
    rad = round(dia / 2.0 + 0.175, 3)
    for x in (-xr, xr):
        for y in yb:
            a, b = (x, y, zp - off), (x, y, off)
            bolts.append(m.line(a, b))
            spiders += [(m.p(*a), GROUPS["plate_a"]), (m.p(*b), GROUPS["col_web"])]
            if dbl:
                c = (x, y, -zp + off)
                bolts.append(m.line(b, c))
                spiders.append((m.p(*c), GROUPS["plate_b"]))

    m.material_elastic(1)
    for name, t in (("col_flange", tf), ("col_web", tw), ("plate_a", tp)) + ((("plate_b", tp),) if dbl else ()):
        m.shell_group(GROUPS[name], t)
    # Bolt axis = global Y; orient = global Z (column axis): NODAL_FORCE-S = axial, -T = across the depth.
    m.bolt_beams(GROUPS["bolts"], 1, dia, bolts, orient=(0.0, 0.0, 1.0))
    for master, grp in spiders:
        m.spider(master, grp, rad)
    m.fix_lines(fixed)

    # Top end: P as a uniform stress, V along the depth on the web, flange couple V Ls / (2 yf) for M = 0 at x = 0.
    A = 2.0 * bf * tf + 2.0 * yf * tw
    sig = P / A
    c = V * Ls / (2.0 * yf) / bf
    loads = [(sig * tf + c, top_fl[yf], 13), (sig * tf - c, top_fl[-yf], 13), (sig * tw, top_web, 13)]
    if V:
        loads.append((V / (2.0 * yf), top_web, 11))
    m.line_loads(loads)

    R = (P * P + V * V) ** 0.5
    nb = n * (2 if dbl else 1)
    info = {
        "groups": GROUPS, "bolt_row_x": xr, "column_end_x": x_end, "bolt_y": yb, "plate_width": W,
        "expected": {"P": P, "V": V, "resultant_per_part": R, "bolt_force_uniform": R / n,
                     "bolt_force_per_plane_uniform": R / nb},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells; web plate%s %.3f x %.2f x %.2f in (t x width x length), "
            "flanges not spliced; gap %.2f in between the column ends." % ("s" if dbl else "", tp, W, 2 * B, 2 * x_end),
            "Bolts: beam elements with washer spiders, %s shear; no pretension, no hole clearance." %
            ("double" if dbl else "single"),
            "Bottom stub end fixed; top stub end (%.1f in) loaded by P = %g kip (uniform stress), V = %g kip and a "
            "flange couple so that M = 0 at the splice." % (Ls, P, V),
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
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["plate_a"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["col_web"],
        "QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Bolt shear resultants (node 1; order: bottom part then top part, across the web; double plates give two
    elements per bolt), with the axial (S) and depth (T) components."""
    import re
    out = {"bolt_shear": [], "bolt_s_axial": [], "bolt_t_depth": [], "peaks": {}}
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
            sv, t = float(m.group(2)), float(m.group(3))
            out["bolt_shear"].append(round((sv * sv + t * t) ** 0.5, 3))
            out["bolt_s_axial"].append(round(sv, 3))
            out["bolt_t_depth"].append(round(t, 3))
        m = re.match(r"\s*(-?\d\.\d+E[+-]\d+), time", s)
        if m and var:
            if var.endswith("REACTION_SUM"):
                out[var] = round(float(m.group(1)), 4)
            else:
                out["peaks"].setdefault("%s %s" % (zone, var), float(m.group(1)))
    return out
