"""Family: column base plate on concrete, axial + major-axis moment (RCSA Bentley.AISC.BasePlate).

Shell plate and W column stub; concrete as compression-only area springs under the plate (optionally
capped at the bearing strength); anchors as tension-only springs to ground. Global frame used directly:
x = column depth (major axis), y = flange width, z up; plate mid-surface at z = 0.
Verified reference: C:/Dev/adina-work/BasePlateJ4 (anchors 37.3 kip each, RCSA 38.3; plate 32.7 ksi).
"""
from aui import AuiModel, cells, unique_sorted
from common import tensile_area
from sections import lookup
from welds import Welds, forces as weld_forces, plo_lines as weld_plo_lines

GROUPS = {"plate": 1, "col_flange": 2, "col_web": 3, "bearing": 4, "anchors": 5}

DEFAULTS = {
    "stub_length": 24.0,
    "mesh": 1.0,
    "k_bearing": 150.0,       # kip/in^3 per area (grout/concrete), compression only
    "k_lateral": 1.0,         # kip/in^3 per area, stability only
    "bearing_cap": None,      # ksi; e.g. phi 0.85 fc' sqrt(A2/A1) to cap the bearing springs
    "plate_fy": None,         # ksi; bilinear plate when given
    "steps": 10,
    "max_factor": 1.0,        # load factor at the end of the ramp
    "weld_model": "rigid",    # "rigid" (shared nodes) or "springs" (column-to-plate weld force per inch)
    "k_weld": 1.0e5,          # kip/in per weld node and direction
    "k_weld_rot": 1.0e5,      # kip-in/rad per weld node
}

_LAST = {"welds": []}         # weld names of the last build (read by plo; validate.py restores them for summarize)


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    cl = lookup(q["column"]["section"], sections_dir)
    pl, an, ld = q["plate"], q["anchors"], q["load"]
    N, B, tp = pl["N"], pl["B"], pl["t"]
    P, M = float(ld["P"]), float(ld.get("M", 0.0))   # P compression +, M (kip-in) + = tension on the -x flange
    xf, yf = (cl["d"] - cl["tf"]) / 2.0, cl["bf"] / 2.0
    tf, tw = cl["tf"], cl["tw"]
    coords = [(float(x), float(y)) for x, y in an["coords"]]   # (x along N, y along B), plate centre origin
    # Snap anchors lying within `snap` of a column grid line (avoids sliver elements); reported below.
    snap, snapped = q.get("snap", 0.25), []
    for i, (x, y) in enumerate(coords):
        nx = min((-xf, xf), key=lambda v: abs(v - x))
        ny = min((-yf, 0.0, yf), key=lambda v: abs(v - y))
        x2 = nx if 0 < abs(nx - x) <= snap else x
        y2 = ny if 0 < abs(ny - y) <= snap else y
        if (x2, y2) != (x, y):
            snapped.append("(%g, %g) -> (%g, %g)" % (x, y, x2, y2))
            coords[i] = (x2, y2)

    xs = unique_sorted([-N / 2.0, N / 2.0, -xf, xf] + [c[0] for c in coords])
    ys = unique_sorted([-B / 2.0, B / 2.0, -yf, 0.0, yf] + [c[1] for c in coords])
    if not (N / 2.0 > xf and B / 2.0 >= yf):
        raise ValueError("Plate must extend past the column flanges")

    m = AuiModel("RCSA base plate %s %gx%gx%g P=%g M=%g" % (q["column"]["section"], N, B, tp, P, M / 12.0),
                 to_global=lambda x, y, z: (x, y, z), default_mesh=q["mesh"])
    H = q["stub_length"]

    top = {}
    for x0 in (-xf, xf):
        top[x0] = [m.line((x0, ya, H), (x0, yb, H)) for ya, yb in ((-yf, 0.0), (0.0, yf))]
    web_top = [m.line((-xf, 0.0, H), (xf, 0.0, H))]

    plate = [m.surf([(xa, ya, 0.0), (xb, ya, 0.0), (xb, yb, 0.0), (xa, yb, 0.0)], GROUPS["plate"])
             for xa, xb in cells(xs) for ya, yb in cells(ys)]
    weld_springs = q["weld_model"] == "springs"
    wl = Welds(m, q["mesh"], None)
    wt = 1 if weld_springs else 0          # column bottom edges get their own nodes (tag 1) on the plate
    if weld_springs:
        d16 = q.get("weld_sixteenths")
        thr = lambda n_sides: n_sides * 0.7071 * d16 / 16.0 if d16 else None
        for x0, side in ((-xf, "flange_minus_x"), (xf, "flange_plus_x")):
            wl.direct(side, [(x0, y, 0.0) for y in (-yf, 0.0, yf)], thr(2))
        wl.direct("web", [(x, 0.0, 0.0) for x in (-xf, xf)], thr(2))
    for x0 in (-xf, xf):
        for ya, yb in ((-yf, 0.0), (0.0, yf)):
            m.surf([(x0, ya, 0.0, wt), (x0, yb, 0.0, wt), (x0, yb, H, 0), (x0, ya, H, 0)], GROUPS["col_flange"])
    m.surf([(-xf, 0.0, 0.0, wt), (xf, 0.0, 0.0, wt), (xf, 0.0, H, 0), (-xf, 0.0, H, 0)], GROUPS["col_web"])

    if q["plate_fy"]:
        m.material_bilinear(2, q["plate_fy"])
    m.material_elastic(1)
    m.shell_group(GROUPS["plate"], tp, 2 if q["plate_fy"] else 1)
    m.shell_group(GROUPS["col_flange"], tf, ncoincide="DOMAIN" if weld_springs else "ALL")
    m.shell_group(GROUPS["col_web"], tw, ncoincide="DOMAIN" if weld_springs else "ALL")

    kb, cap = q["k_bearing"], q["bearing_cap"]
    if cap:
        dcap = cap / kb
        bearing = [(1.0, 1e-3 * kb), (0.0, 0.0), (-dcap, -cap), (-1.0, -cap - 1e-3 * kb * (1.0 - dcap))]
    else:
        bearing = [(1.0, 1e-3 * kb), (0.0, 0.0), (-1.0, -kb)]
    d_a = an["dia"]
    L_a = an.get("stretch_length", an.get("grout", 2.0) + tp + 8.0 * d_a)
    k_a = 29000.0 * tensile_area(d_a) / L_a
    m.propertyset(1, k=q["k_lateral"], area=True)
    m.nonlinear_k(1, bearing)
    m.nonlinear_k(2, [(1.0, k_a), (0.0, 0.0), (-1.0, -1e-3 * k_a)])
    m.propertyset(2, nk=1, area=True)
    m.propertyset(3, nk=2)
    # Grounded springs: relative displacement = plate displacement (uplift +).
    m.spring_group(GROUPS["bearing"], 1)
    m.elfaceset_group(1, GROUPS["plate"])
    m.spring_elfacesets(GROUPS["bearing"], [(1, 1, 1, 0, None, 1), (2, 1, 2, 0, None, 1), (3, 1, 3, 0, None, 2)])
    m.spring_group(GROUPS["anchors"], 3)
    m.spring_points(GROUPS["anchors"], [(i, m.p(x, y, 0.0), 3, 0, None, 3)
                                        for i, (x, y) in enumerate(coords, start=1)])
    if wl.items:
        # Property sets 5 / 6: 1-3 are bearing and anchors here.
        wl.emit(q["k_weld"], q["k_weld_rot"], nk=5, pset=5, pset_rot=6)
    _LAST["welds"] = wl.names

    area = 2.0 * cl["bf"] * tf + 2.0 * xf * tw
    sigma = P / area
    couple = M / (2.0 * xf) / cl["bf"]
    m.line_loads([(-(sigma * tf - couple), top[-xf], 13),
                  (-(sigma * tf + couple), top[xf], 13),
                  (-(sigma * tw), web_top, 13)])
    m.ramp(q["steps"], q["max_factor"])

    info = {
        "groups": GROUPS, "anchor_coords": coords, "k_anchor": k_a, "anchor_stretch_length": L_a, "welds": wl.info(),
        "expected": {"P": P, "M": M},
        "assumptions": [
            "Plate and column stub (%.0f in) as mid-surface shells, %s plate." %
            (H, "bilinear Fy=%g ksi" % q["plate_fy"] if q["plate_fy"] else "elastic"),
            "Bearing: compression-only area springs %g kip/in^3%s; lateral %g kip/in^3 (stability)." %
            (kb, " capped at %g ksi" % cap if cap else "", q["k_lateral"]),
            "Anchors: tension-only springs k = E At / L, L = %.2f in (grout + plate + 8d) = %.0f kip/in." % (L_a, k_a),
            "Axial load spread by area; moment as a flange couple M/(d - tf) over bf. Shear not modelled.",
            ("Column-to-plate welds = springs k = %g kip/in per node and direction (flanges and web), rotations "
             "tied." % q["k_weld"]) if weld_springs else "Column-to-plate welds = shared nodes.",
        ] + (["Anchors snapped to column grid lines: " + ", ".join(snapped)] if snapped else []),
    }
    return m, info


def plo(case):
    g = GROUPS
    return "\n".join([
        "FILEECHO OPTION=FILE FILE='post.plg'", "FILELOG OPTION=FILE FILE='post.plg'",
        "CONTROL PROMPT=NO", "FILELIST OPTION=FILE FILE='post.pls'",
        "LOADPORTHOLE CREATE '%s.por'" % case, "RESPRANGE LOAD-STEP TSTART=LATEST",
        "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE X-COORDINATE Y-COORDINATE" % g["anchors"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["plate"],
        "ZONEMAX ZONENAME=EG%d TYPE=MINIMUM NUMBER=1 VARIABLES=Z-DISPLACEMENT" % g["plate"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=Z-DISPLACEMENT" % g["plate"],
    ] + weld_plo_lines(_LAST["welds"]) + [
        "QUIT IMMEDIATE=YES", ""])


def summarize(pls, k_bearing=150.0):
    import re
    out = {"anchors": [], "peaks": {}}
    zone, var = None, None
    for s in pls.splitlines():
        mm = re.search(r"(?:Listing for|Scanning for maximum in) zone (\w+)", s)
        if mm:
            zone = mm.group(1)
        mm = re.match(r"\s*Variable (\S+):", s)
        if mm:
            var = mm.group(1)
        mm = re.match(r"\s*Int point 1\s+(-?\d\.\d+E[+-]\d+)\s+(-?\d\.\d+E[+-]\d+)\s+(-?\d\.\d+E[+-]\d+)", s)
        if mm and zone == "EG%d" % GROUPS["anchors"]:
            f, x, y = (float(v) for v in mm.groups())
            out["anchors"].append({"x": x, "y": y, "tension": round(f, 2)})
        mm = re.match(r"\s*(-?\d\.\d+E[+-]\d+), time", s)
        if mm and var:
            out["peaks"].setdefault(var, float(mm.group(1)))
    uz_min = out["peaks"].get("Z-DISPLACEMENT")
    if uz_min is not None and uz_min < 0:
        out["bearing_peak_uncapped"] = round(-k_bearing * uz_min, 3)
    out["anchor_tension_max"] = max((a["tension"] for a in out["anchors"]), default=0.0)
    welds = weld_forces(pls, _LAST["welds"])
    if welds:
        out["welds"] = welds
    return out
