"""Family: bolted HSS end-plate splice (RCSA Bentley.AISC.EndPlateBS beam splice, EndPlateCS column splice),
bolts on two sides.

Configuration implemented: rectangular/square HSS, one row of n bolts (gage g) above the top wall and one below
the bottom wall, axial force + shear + strong-axis moment. Symmetric half model: the mirror end plate is a
rigid plane at the faying surface (x = 0). Local frame: x along the member, y = HSS height, z across.
"orientation": "column" writes the member along global Z (EndPlateCS); default beam along global X.
"""
from aui import AuiModel, cells, unique_sorted
from common import tensile_area
from sections import lookup

GROUPS = {"plate": 1, "wall_tb": 2, "wall_side": 3, "contact": 4, "bolt_axial": 5, "bolt_shear": 6}

DEFAULTS = {
    "mesh_fine": 0.5,
    "k_contact": 10000.0,     # kip/in^3 per area, compression only
    "k_bolt_shear": 1000.0,   # kip/in per bolt and direction
    "steps": 10,
}


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    hs = lookup(q["member"]["section"], sections_dir)
    H, B, t = hs["a"], hs["b"], hs["t"]
    pl, bo, ld = q["plate"], q["bolts"], q["load"]
    tp, dia, g = pl["t"], bo["dia"], bo["g"]
    dcol, lev, leh = bo["d"], bo["lev"], bo["leh"]
    P, V, M = float(ld.get("P", 0.0)), float(ld.get("V", 0.0)), float(ld.get("M", 0.0))  # P tension +; M + = -y side in tension
    nb = bo.get("n", 2)
    zbolts = [(i - (nb - 1) / 2.0) * g for i in range(nb)]

    yw, zw = (H - t) / 2.0, (B - t) / 2.0            # wall mid-surfaces
    ybolt = H / 2.0 + dcol
    yp = ybolt + lev
    zp = pl.get("width", max(B, (nb - 1) * g + 2 * leh)) / 2.0
    xp = tp / 2.0
    if zp < zw:
        raise ValueError("Plate narrower than the HSS is not implemented")

    L = M / V if V > 0 and 1.5 * H <= M / V <= 120.0 else 2.0 * H
    couple = (M - V * L) / (2.0 * yw)

    column = q.get("orientation") == "column"
    m = AuiModel("RCSA HSS EP splice %s P=%g V=%g M=%g" % (q["member"]["section"], P, V, M / 12.0),
                 to_global=(lambda x, y, z: (y, z, x)) if column else None, default_mesh=q["mesh_fine"])
    dir_x, dir_y = (13, 11) if column else (11, 13)
    fine = q["mesh_fine"]
    zg = unique_sorted([-zp, -zw, 0.0, zw, zp] + zbolts)
    yg = unique_sorted([-yp, -ybolt, -yw, 0.0, yw, ybolt, yp])
    zt = [z for z in zg if -zw <= z <= zw]
    ys = [y for y in yg if -yw <= y <= yw]

    for ya, yb in cells(yg):
        for za, zb in cells(zg):
            m.surf([(xp, ya, za), (xp, yb, za), (xp, yb, zb), (xp, ya, zb)], GROUPS["plate"], fine, mapped=True)
    for yy in (yw, -yw):
        for za, zb in cells(zt):
            m.surf([(xp, yy, za), (L, yy, za), (L, yy, zb), (xp, yy, zb)], GROUPS["wall_tb"], fine, mapped=True)
    for zz in (zw, -zw):
        for ya, yb in cells(ys):
            m.surf([(xp, ya, zz), (L, ya, zz), (L, yb, zz), (xp, yb, zz)], GROUPS["wall_side"], fine, mapped=True)

    tip_top = [m.line((L, yw, za), (L, yw, zb)) for za, zb in cells(zt)]
    tip_bot = [m.line((L, -yw, za), (L, -yw, zb)) for za, zb in cells(zt)]
    tip_side = [m.line((L, ya, zz), (L, yb, zz)) for zz in (zw, -zw) for ya, yb in cells(ys)]
    bolts = [m.p(xp, yy, zz) for yy in (ybolt, -ybolt) for zz in reversed(zbolts)]

    m.material_elastic(1)
    # STANDARD shells: 6-DOF side-wall nodes had a singular drilling rotation.
    m.shell_group(GROUPS["plate"], tp, shelltype=None)
    m.shell_group(GROUPS["wall_tb"], t, shelltype=None)
    m.shell_group(GROUPS["wall_side"], t, shelltype=None)

    kc = q["k_contact"]
    k_bolt = 29000.0 * tensile_area(dia) / tp        # half bolt (grip 2 tp) to the symmetry plane
    m.nonlinear_k(1, [(1.0, 1.0e-5 * kc), (0.0, 0.0), (-1.0, -kc)])
    m.nonlinear_k(2, [(1.0, k_bolt), (0.0, 0.0), (-1.0, -1.0e-3 * k_bolt)])
    ks = q["k_bolt_shear"]
    # Linear spring groups give no ELASTIC_FORCE output: linear-symmetric curve.
    m.nonlinear_k(3, [(1.0, ks), (0.0, 0.0), (-1.0, -ks)])
    m.propertyset(1, nk=1, area=True)
    m.propertyset(2, nk=2)
    m.propertyset(3, nk=3)
    dn, dt = (3, (1, 2)) if column else (1, (2, 3))   # global DOF normal to the plate / in its plane
    m.spring_group(GROUPS["contact"], 1)
    m.elfaceset_group(1, GROUPS["plate"])
    m.spring_elfacesets(GROUPS["contact"], [(1, 1, dn, 0, None, 1)])
    m.spring_group(GROUPS["bolt_axial"], 2)
    m.spring_points(GROUPS["bolt_axial"], [(i, a, dn, 0, dn, 2) for i, a in enumerate(bolts, start=1)])
    m.spring_group(GROUPS["bolt_shear"], 3)
    m.spring_points(GROUPS["bolt_shear"], [(2 * i + k + 1, a, d, 0, d, 3)
                                           for i, a in enumerate(bolts) for k, d in enumerate(dt)])

    perim = 2.0 * (2 * yw + 2 * zw)
    f_c = couple / (2.0 * zw)
    loads = [(V / (2.0 * 2 * yw), tip_side, dir_y)] if abs(V) > 1e-9 else []
    if abs(P) > 1e-9:
        loads.append((P / perim, tip_top + tip_bot + tip_side, dir_x))
    if abs(couple) > 1e-9:
        loads += [(-f_c, tip_top, dir_x), (f_c, tip_bot, dir_x)]
    m.line_loads(loads)
    m.ramp(q["steps"])

    arm = ybolt + yw                                  # tension bolt row to the compression wall
    info = {
        "groups": GROUPS, "stub_length": L, "tip_couple_force": couple, "k_bolt": k_bolt,
        "bolt_rows_y": [ybolt, -ybolt], "plate": {"width": 2 * zp, "height": 2 * yp},
        "expected": {"P": P, "V_total": V, "M_face": M,
                     "bolt_tension_no_prying": P / (2.0 * nb) + abs(M) / (nb * arm),
                     "bolt_shear": V / (2.0 * nb)},
        "assumptions": [
            "Linear elastic steel; mid-surface shells (HSS corners square at the mid-surface); plate "
            "%.2f x %.2f in (width x height)%s." % (2 * zp, 2 * yp, "" if "width" in pl else
                                                    " = max(B, (n - 1) g + 2 Leh) x (H + 2 d + 2 Lev)"),
            "Symmetric half model: rigid mirror plane at the faying surface; compression-only grounded area "
            "springs %g kip/in^3." % kc,
            "Bolts: tension-only axial springs k = E At / tp = %.0f kip/in (half bolt), shear springs %g kip/in; "
            "no pretension." % (k_bolt, q["k_bolt_shear"]),
            "HSS stub %.1f in; tip loads: shear on the side walls, axial uniform on the perimeter%s." %
            (L, "" if abs(couple) < 1e-9 else ", flange couple on the top/bottom walls"),
            "Welds = shared nodes (all-around weld).",
        ],
    }
    return m, info


def plo(case):
    g = GROUPS
    return "\n".join([
        "FILEECHO OPTION=FILE FILE='post.plg'", "FILELOG OPTION=FILE FILE='post.plg'",
        "CONTROL PROMPT=NO", "FILELIST OPTION=FILE FILE='post.pls'",
        "LOADPORTHOLE CREATE '%s.por'" % case, "RESPRANGE LOAD-STEP TSTART=LATEST",
        "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["bolt_axial"],
        "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["bolt_shear"],
        "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["contact"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["plate"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["wall_tb"],
        "QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Bolt axial forces (top row 2, bottom row 2), bolt shear resultants, contact total."""
    import math
    import re
    out = {"bolt_tension": [], "bolt_shear": [], "contact_compression_total": 0.0, "peaks": {}}
    zone, var, shear = None, None, []
    for s in pls.splitlines():
        mm = re.search(r"(?:Listing for|Scanning for maximum in) zone (\w+)", s)
        if mm:
            zone = mm.group(1)
        mm = re.match(r"\s*Variable (\S+):", s)
        if mm:
            var = mm.group(1)
        mm = re.match(r"\s*Int point 1\s+(-?\d\.\d+E[+-]\d+)", s)
        if mm:
            v = float(mm.group(1))
            if zone == "EG%d" % GROUPS["bolt_axial"]:
                out["bolt_tension"].append(round(v, 2))
            elif zone == "EG%d" % GROUPS["bolt_shear"]:
                shear.append(v)
            elif zone == "EG%d" % GROUPS["contact"] and v < 0:
                out["contact_compression_total"] += v
        mm = re.match(r"\s*(-?\d\.\d+E[+-]\d+), time", s)
        if mm and var and not var.endswith("REACTION_SUM"):
            out["peaks"].setdefault("%s %s" % (zone, var), float(mm.group(1)))
    out["bolt_shear"] = [round(math.hypot(shear[i], shear[i + 1]), 2) for i in range(0, len(shear) - 1, 2)]
    out["contact_compression_total"] = round(out["contact_compression_total"], 2)
    out["bolt_tension_sum"] = round(sum(out["bolt_tension"]), 2)
    return out
