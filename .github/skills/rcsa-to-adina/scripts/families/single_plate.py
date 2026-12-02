"""Family: single plate (shear tab) - RCSA Bentley.AISC.SPlateBCF / SPlateBCW / SPlateBG.

Supports: "column_flange" (BCF), "column_web" (BCW), "girder" (BG, beam top flush with the girder top,
beam top flange coped). Local frame: x along the beam from the support face (weld at x = 0 face), y up,
z out of the beam-web plane; the plate lies in z = 0 and the beam web laps it at z = tp/2 + tw/2.
Written to ADINA with y (vertical) along global Z.
Verified reference: C:/Dev/adina-work/SPJ1 (BCF; bolt shears 8.26/11.74/11.74/8.26 kip).

Optional modelling levels (independent): bolt_model "bearing" (per-bolt nonlinear bearing/tearout springs),
holes (octagonal standard holes in the plate), material "plastic" (bilinear steel, 5 % strain limit).
"""
import math

from aui import AuiModel, cells, unique_sorted
from sections import lookup
from supports import support_section, _support_hss_face
from welds import Welds, forces as weld_forces, plo_lines as weld_plo_lines

GROUPS = {"sup_flange": 1, "sup_web": 2, "plate": 3, "beam_flange": 4, "beam_web": 5, "bolts": 6,
          "bearing": 7, "bolt_ties": 8}

# (Fy, Fu) ksi by normalised grade name; params Fy / Fu override.
STEELS = {"A36": (36.0, 58.0), "A57250": (50.0, 65.0), "A992": (50.0, 65.0), "A52950": (50.0, 65.0),
          "A57242": (42.0, 60.0), "A588": (50.0, 70.0)}
# AISC 360-16 Table J3.2 nominal shear stress Fnv (ksi); N = threads included, X = excluded.
BOLT_FNV = {"A325N": 54.0, "A325X": 68.0, "A490N": 68.0, "A490X": 84.0,
            "F3125A325N": 54.0, "F3125A325X": 68.0, "F3125A490N": 68.0, "F3125A490X": 84.0}
# AISC Manual Part 7 (IC method) bolt load-deformation R = Rult (1 - e^(-10 D))^0.55, D_max = 0.34 in.
BEARING_D = (0.005, 0.01, 0.02, 0.04, 0.07, 0.1, 0.15, 0.2, 0.27, 0.34)

DEFAULTS = {
    "support": "column_flange",
    "setback": 0.5,           # beam end gap to the support face (RCSA Setback; < 0.25 -> 0.5 used)
    "stub_length": 36.0,      # beam stub from the support face
    "support_half_length": 36.0,
    "basis": "bolts",         # inflection point: "bolts" (RCSA basis), "weld", or "tip" (plain cantilever)
    "mesh_fine": 0.5,
    "mesh_coarse": 1.0,
    "bolt_offset": 0.05,      # spider masters just off each ply (must not be nodes of that ply)
    "weld_model": "rigid",    # "rigid" (shared nodes) or "springs" (weld force per inch output)
    "k_weld": 1.0e5,          # kip/in per weld node and direction
    "k_weld_rot": 1.0e5,      # kip-in/rad per weld node (double fillet: rotations tied)
    "bolt_model": "rigid",    # "rigid" (bolt beam + spiders) or "bearing" (nonlinear bearing/tearout springs)
    "holes": False,           # True: octagonal standard holes (d + 1/16) in the plate, bolt tied to the hole edge
    "material": "elastic",    # "elastic" or "plastic" (bilinear, Et = E/100; report vs strain_limit)
    "strain_limit": 0.05,     # plastic strain limit (CBFEM convention)
    "k_tie": 1.0e6,           # bearing model: stiff ties for the bolt axial and rotational DOFs
    "steps": 10,              # load steps when bearing springs or plasticity are on
    "max_factor": 1.0,        # final load = max_factor x V (> 1 to push towards the capacity)
}

_LAST = {"welds": [], "bearing": False, "plastic": False}   # options of the last build (read by plo)


def _norm(name):
    return "".join(ch for ch in str(name).upper().replace("GR", "") if ch.isalnum())


def _steel(part, default="A992"):
    """(Fy, Fu) of a params part ({"material": "A36", "Fy": .., "Fu": ..})."""
    fy, fu = STEELS.get(_norm(part.get("material", default)), STEELS[default])
    return float(part.get("Fy", fy)), float(part.get("Fu", fu))


def _bearing_curve(r_neg, r_pos):
    """Nonlinear-K rows (relative displacement, force), ascending; flat with a 1 % rise past D_max."""
    f = lambda d: (1.0 - math.exp(-10.0 * d)) ** 0.55
    tail = f(BEARING_D[-1]) + 0.01
    neg = [(-2.0, -r_neg * tail)] + [(-d, -r_neg * f(d)) for d in reversed(BEARING_D)]
    pos = [(d, r_pos * f(d)) for d in BEARING_D] + [(2.0, r_pos * tail)]
    return neg + [(0.0, 0.0)] + pos


def _hole_block(m, xc, yc, h, r, fine, group, z=0.0):
    """Square 2h x 2h around a bolt with an octagonal hole (circumradius r) in the plane z: 8 mapped quads. The
    square sides are split at the bolt row / bolt line so the neighbouring cells share nodes (h is a multiple of
    the mesh size)."""
    nt = max(1, int(round(h / fine)))
    nr = max(1, int(math.ceil((h - r) / fine - 1e-9)))
    ring = []
    for i in range(9):
        c, s = math.cos(math.radians(45.0 * i)), math.sin(math.radians(45.0 * i))
        ring.append(((xc + r * c, yc + r * s, z), (xc + h * round(c), yc + h * round(s), z)))
    for (h0, o0), (h1, o1) in zip(ring[:-1], ring[1:]):
        m.surf([h0, o0, o1, h1], group, (nr, nt), mapped=True)
    return nr


def _support_column_flange(m, sup, ycs, y_conn, fine, coarse, L, web_fine=False):
    """Column W, beam on the flange: near flange mid-surface at x = -tf/2, web in z = 0.
    web_fine: the web shares the weld line (x1, y, 0); keep it fine there (weld springs need matching NDIV)."""
    x1, x2 = -sup["tf"] / 2.0, -(sup["d"] - sup["tf"] / 2.0)
    zc = sup["bf"] / 2.0
    fixed = []
    for yy in (-L, L):
        for xs in (x1, x2):
            fixed += [m.line((xs, yy, za), (xs, yy, zb)) for za, zb in ((-zc, 0.0), (0.0, zc))]
        fixed.append(m.line((x2, yy, 0.0), (x1, yy, 0.0)))
    for ya, yb in cells(ycs):
        conn = y_conn[0] - 1e-6 <= ya and yb <= y_conn[1] + 1e-6
        for xs in (x1, x2):
            for za, zb in ((-zc, 0.0), (0.0, zc)):
                m.surf([(xs, ya, za), (xs, yb, za), (xs, yb, zb), (xs, ya, zb)], GROUPS["sup_flange"],
                       fine if conn and xs == x1 else coarse)
        m.surf([(x2, ya, 0.0), (x1, ya, 0.0), (x1, yb, 0.0), (x2, yb, 0.0)], GROUPS["sup_web"],
               fine if web_fine and conn else coarse)
    return x1, fixed, [(GROUPS["sup_flange"], sup["tf"]), (GROUPS["sup_web"], sup["tw"])]


def _support_column_web(m, sup, ycs, y_conn, fine, coarse, L, zbeam):
    """Column W, beam on the web: web mid-surface at x = -tw/2, flanges at z = +/-(d - tf)/2."""
    xw, zf, hb = -sup["tw"] / 2.0, (sup["d"] - sup["tf"]) / 2.0, sup["bf"] / 2.0
    if zbeam[0] <= -zf + sup["tf"] / 2.0 or zbeam[1] >= zf - sup["tf"] / 2.0:
        raise ValueError("Beam flange does not fit between the column flanges (cope not modelled)")
    zs = unique_sorted([-zf, 0.0, zf])
    xs = [xw - hb, xw, xw + hb]
    fixed = []
    for yy in (-L, L):
        fixed += [m.line((xw, yy, za), (xw, yy, zb)) for za, zb in cells(zs)]
        for zz in (-zf, zf):
            fixed += [m.line((xa, yy, zz), (xb, yy, zz)) for xa, xb in cells(xs)]
    for ya, yb in cells(ycs):
        conn = y_conn[0] - 1e-6 <= ya and yb <= y_conn[1] + 1e-6
        for za, zb in cells(zs):
            m.surf([(xw, ya, za), (xw, yb, za), (xw, yb, zb), (xw, ya, zb)], GROUPS["sup_web"],
                   fine if conn else coarse)
        for zz in (-zf, zf):
            for xa, xb in cells(xs):
                m.surf([(xa, ya, zz), (xb, ya, zz), (xb, yb, zz), (xa, yb, zz)], GROUPS["sup_flange"], coarse)
    return xw, fixed, [(GROUPS["sup_flange"], sup["tf"]), (GROUPS["sup_web"], sup["tw"])]


def _support_girder(m, sup, beam_d, y_conn, y_rows, fine, coarse, L):
    """Girder W along z, top flush with the beam top: web mid-surface at x = -tw/2."""
    xw, hb = -sup["tw"] / 2.0, sup["bf"] / 2.0
    y_top = beam_d / 2.0 - sup["tf"] / 2.0
    y_bot = beam_d / 2.0 - sup["d"] + sup["tf"] / 2.0
    if y_conn[0] <= y_bot + sup["tf"] / 2.0:
        raise ValueError("Plate extends below the girder web")
    ys = unique_sorted([y_bot, y_top] + list(y_rows))
    zs = unique_sorted([-L, 0.0, L])
    xs = [xw - hb, xw, xw + hb]
    fixed = []
    for zz in (-L, L):
        fixed += [m.line((xw, ya, zz), (xw, yb, zz)) for ya, yb in cells(ys)]
        for yy in (y_bot, y_top):
            fixed += [m.line((xa, yy, zz), (xb, yy, zz)) for xa, xb in cells(xs)]
    for ya, yb in cells(ys):
        conn = y_conn[0] - 1e-6 <= ya and yb <= y_conn[1] + 1e-6
        for za, zb in cells(zs):
            m.surf([(xw, ya, za), (xw, yb, za), (xw, yb, zb), (xw, ya, zb)], GROUPS["sup_web"],
                   fine if conn else coarse)
    for yy in (y_bot, y_top):
        for za, zb in cells(zs):
            for xa, xb in cells(xs):
                m.surf([(xa, yy, za), (xb, yy, za), (xb, yy, zb), (xa, yy, zb)], GROUPS["sup_flange"], coarse)
    return xw, fixed, [(GROUPS["sup_flange"], sup["tf"]), (GROUPS["sup_web"], sup["tw"])], xw + hb


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    sup_key = "girder" if q["support"] == "girder" else "column"
    bm, sup = lookup(q["beam"]["section"], sections_dir), support_section(lookup(q[sup_key]["section"], sections_dir))
    pl, bo, V = q["plate"], q["bolts"], float(q["load"]["V"])
    n, s, lev, leh, a, dia = int(bo["n"]), bo["pitch"], bo["lev"], bo["leh"], bo["a"], bo["dia"]
    tp = pl["t"]

    ybf, bf, tw, tfb = (bm["d"] - bm["tf"]) / 2.0, bm["bf"], bm["tw"], bm["tf"]
    zw = tp / 2.0 + tw / 2.0
    x_b0, x_tip = (q["setback"] if q["setback"] >= 0.25 else 0.5), q["stub_length"]

    # Bolt rows: plate centred on the beam depth unless "dtop" (plate top below beam top) is given.
    h = (n - 1) * s + 2 * lev
    y_top = bm["d"] / 2.0 - pl["dtop"] if pl.get("dtop") is not None else h / 2.0
    y_pl = [y_top - h, y_top]
    bolt_y = [y_top - lev - i * s for i in range(n)][::-1]
    if y_pl[1] > ybf - tfb / 2.0 or y_pl[0] < -ybf + tfb / 2.0:
        raise ValueError("Plate does not fit between the beam flanges")

    # Top cope (girder support): RCSA Dc1 (depth) and Ct (length) from the support face.
    cope = q.get("cope") or {}
    dc, ct = float(cope.get("depth", 0.0)), float(cope.get("length", 0.0))
    y_cope = bm["d"] / 2.0 - dc if dc > 0 else None
    if y_cope is not None and y_pl[1] > y_cope:
        raise ValueError("Plate top is above the cope")

    if q["bolt_model"] not in ("rigid", "bearing") or q["material"] not in ("elastic", "plastic"):
        raise ValueError("bolt_model must be rigid/bearing and material elastic/plastic")
    bearing, holes, plastic = q["bolt_model"] == "bearing", bool(q["holes"]), q["material"] == "plastic"
    dh = float(bo.get("hole", dia + 1.0 / 16.0))

    label = {"column_flange": "BCF", "column_web": "BCW", "girder": "BG", "hss_face": "HSS"}[q["support"]]
    weld_springs = q.get("weld_model", "rigid") == "springs"
    m = AuiModel("RCSA SP %s %s to %s V=%g kip" % (label, q["beam"]["section"], q[sup_key]["section"], V),
                 default_mesh=q["mesh_fine"] if weld_springs else q["mesh_coarse"])
    fine, coarse, L = q["mesh_fine"], q["mesh_coarse"], q["support_half_length"]
    yg = unique_sorted(y_pl + bolt_y)
    xs_pl = [a, a + leh]
    if holes:
        # Hole block half-size: a multiple of the mesh size that fits between bolts, plate edges and the weld.
        hh = int(min(s / 2.0, lev, leh, a, 2.0 * dh) / fine + 1e-9) * fine
        if hh < 1.25 * dh / 2.0:
            raise ValueError("holes: no room for the hole mesh (reduce mesh_fine to %.3f or less)"
                             % (min(s / 2.0, lev, leh, a) / 2.0))
        yg = unique_sorted(yg + [y + d for y in bolt_y for d in (-hh, hh)])
        xs_pl = unique_sorted([a - hh, a, a + hh, a + leh])
    zf_beam = [zw - bf / 2.0, zw, zw + bf / 2.0]

    if q["support"] == "column_flange":
        x_weld, fixed, sup_groups = _support_column_flange(m, sup, unique_sorted([-L, L] + yg), y_pl, fine, coarse, L,
                                                           web_fine=weld_springs)
    elif q["support"] == "column_web":
        x_weld, fixed, sup_groups = _support_column_web(m, sup, unique_sorted([-L, L] + yg), y_pl, fine, coarse, L,
                                                        (zf_beam[0], zf_beam[2]))
    elif q["support"] == "girder":
        x_weld, fixed, sup_groups, x_gf = _support_girder(m, sup, bm["d"], y_pl, yg, fine, coarse, L)
        if dc <= 0 or ct <= x_gf:
            raise ValueError("Girder support needs a top cope with length > girder flange overhang (%.2f in)" % x_gf)
    elif q["support"] == "hss_face":
        # Plate edge welded on the face mid-surface along z = 0 (no contact zone: plate is edge-on).
        x_weld, fixed = _support_hss_face(m, sup, unique_sorted([-L, L] + yg), y_pl, [], fine, coarse, L)
        sup_groups = [(GROUPS["sup_flange"], sup["t"]), (GROUPS["sup_web"], sup["t"])]
    else:
        raise ValueError("support must be column_flange, column_web, girder or hss_face")

    # Load lines at the beam tip.
    yw = unique_sorted([-ybf, ybf] + bolt_y + ([y_cope] if y_cope else []))
    xb_st = unique_sorted([x_b0, a, x_tip] + ([ct] if y_cope else []))
    if holes:
        # Web hole blocks must stay clear of the beam end, the flanges and the cope corner (x = ct, y = y_cope).
        room = [s / 2.0, a - x_b0, 2.0 * dh, x_tip - a, ybf - bolt_y[-1], bolt_y[0] + ybf]
        if y_cope is not None:
            room += [y_cope - bolt_y[-1]] + ([abs(ct - a)] if abs(ct - a) > 1e-6 else [])
        hw = int(min(room) / fine + 1e-9) * fine
        if hw < 1.25 * dh / 2.0:
            raise ValueError("holes: no room for the beam web hole mesh (reduce mesh_fine to %.3f or less)"
                             % (min(room) / 2.0))
        yw = unique_sorted(yw + [y + d for y in bolt_y for d in (-hw, hw)])
        xb_st = unique_sorted(xb_st + [a - hw, a + hw])
    tip_web = [m.line((x_tip, ya, zw), (x_tip, yb, zw)) for ya, yb in cells(yw)]
    tip_top = [m.line((x_tip, ybf, za), (x_tip, ybf, zb)) for za, zb in cells(zf_beam)]
    tip_bot = [m.line((x_tip, -ybf, za), (x_tip, -ybf, zb)) for za, zb in cells(zf_beam)]

    off = q["bolt_offset"]
    bolts, spiders, bearing_pairs = [], [], []
    for yy in bolt_y:
        bolts.append(m.line((a, yy, off), (a, yy, zw - off)))
        # Bearing model: the plate spider gets its own master (tag 2) joined to the bolt end by springs.
        p_plate = m.p(a, yy, off, tag=2 if bearing else 0)
        if bearing:
            bearing_pairs.append((p_plate, m.p(a, yy, off)))
        spiders.append((p_plate, GROUPS["plate"]))
        spiders.append((m.p(a, yy, zw - off), GROUPS["beam_web"]))

    wl = Welds(m, fine, None)
    if weld_springs:
        d16 = (q.get("weld") or {}).get("D16")
        # Fillets on both sides of the plate: total throat 2 x 0.707 w.
        wl.direct("plate_to_support", [(x_weld, y, 0.0) for y in yg], 2 * 0.7071 * d16 / 16.0 if d16 else None)
    wt = 1 if weld_springs else 0          # plate corners on the weld line get their own nodes (tag 1)
    in_block = lambda xa, xb, ya, yb, h: holes and any(
        a - h - 1e-6 <= xa and xb <= a + h + 1e-6 and yy - h - 1e-6 <= ya and yb <= yy + h + 1e-6
        for yy in bolt_y)
    for xa, xb in cells([x_weld] + xs_pl):
        ta = wt if xa == x_weld else 0
        for ya, yb in cells(yg):
            if not in_block(xa, xb, ya, yb, hh if holes else 0.0):
                m.surf([(xa, ya, 0.0, ta), (xb, ya, 0.0, 0), (xb, yb, 0.0, 0), (xa, yb, 0.0, ta)], GROUPS["plate"], fine)
    if holes:
        nr = [_hole_block(m, a, yy, hh, dh / 2.0, fine, GROUPS["plate"]) for yy in bolt_y][0]
        nr_w = [_hole_block(m, a, yy, hw, dh / 2.0, fine, GROUPS["beam_web"], zw) for yy in bolt_y][0]

    for xa, xb in cells(xb_st):
        coped = y_cope is not None and xb <= ct + 1e-6
        for ya, yb in cells(yw):
            if (coped and ya >= y_cope - 1e-6) or in_block(xa, xb, ya, yb, hw if holes else 0.0):
                continue
            m.surf([(xa, ya, zw), (xb, ya, zw), (xb, yb, zw), (xa, yb, zw)], GROUPS["beam_web"], fine)
        for yf in ((-ybf,) if coped else (ybf, -ybf)):
            for za, zb in cells(zf_beam):
                m.surf([(xa, yf, za), (xb, yf, za), (xb, yf, zb), (xa, yf, zb)], GROUPS["beam_flange"], fine)

    fy_p, fu_p = _steel(pl, "A36")
    fy_b, fu_b = _steel(q["beam"])
    fy_s, _ = _steel(q[sup_key])
    m.material_elastic(1)
    mat_p, mat_b, mat_s = (2, 3, 4) if plastic else (1, 1, 1)
    if plastic:
        m.material_bilinear(2, fy_p)
        m.material_bilinear(3, fy_b)
        m.material_bilinear(4, fy_s)
    for gid, t in sup_groups:
        m.shell_group(gid, t, material=mat_s)
    m.shell_group(GROUPS["plate"], tp, material=mat_p, ncoincide="DOMAIN" if weld_springs else "ALL")
    m.shell_group(GROUPS["beam_flange"], tfb, material=mat_b)
    m.shell_group(GROUPS["beam_web"], tw, material=mat_b)

    m.bolt_beams(GROUPS["bolts"], 1, dia, bolts, orient=(0.0, 0.0, 1.0))
    if bearing:
        m.gpoints([pp for pp, _ in bearing_pairs])
    radius = q.get("spider_radius", round(dia / 2.0 + 0.175, 3))
    # Holes: the spiders reach only the hole-edge nodes (next ring is (h - r) / nr further out).
    r_hole = round(math.hypot(dh / 2.0, off) + 0.3 * (hh - dh / 2.0) / nr, 3) if holes else radius
    r_hole_w = round(math.hypot(dh / 2.0, off) + 0.3 * (hw - dh / 2.0) / nr_w, 3) if holes else radius
    for master, grp in spiders:
        m.spider(master, grp, r_hole if grp == GROUPS["plate"] else r_hole_w)

    bearing_caps = []
    if bearing:
        # Rult per bolt and direction (AISC J3.6 / J3.10, nominal): min(bolt shear, plate and web bearing/tearout).
        # Relative displacement = bolt - plate: bolt down -> plate tears out below, web above; bolt +x -> plate
        # towards its free edge, web towards the beam end.
        fnv = float(bo.get("Fnv", BOLT_FNV.get(_norm(bo.get("grade", "A325-N")), 54.0)))
        rnv = fnv * math.pi * dia ** 2 / 4.0
        big = 1e9
        rn = lambda lc, t, fu: min(1.2 * lc * t * fu, 2.4 * dia * t * fu)
        plate = lambda lc: rn(lc, tp, fu_p)
        web = lambda lc: rn(lc, tw, fu_b)
        web_end = a - x_b0 - dh / 2.0
        k_tie = q["k_tie"]
        tie_rows, rows = [], []
        m.propertyset(9, k=k_tie)
        for i, (pp, pb) in enumerate(bearing_pairs):
            lc_pl_dn = (bolt_y[0] - y_pl[0] - dh / 2.0) if i == 0 else s - dh
            lc_pl_up = (y_pl[1] - bolt_y[-1] - dh / 2.0) if i == n - 1 else s - dh
            lc_w_up = s - dh if i < n - 1 else (y_cope - bolt_y[-1] - dh / 2.0 if y_cope is not None else big)
            lc_w_dn = s - dh if i > 0 else big
            cap = {"y": bolt_y[i],
                   "down": min(rnv, plate(lc_pl_dn), web(lc_w_up)), "up": min(rnv, plate(lc_pl_up), web(lc_w_dn)),
                   "out": min(rnv, plate(leh - dh / 2.0), web(web_end)), "in": min(rnv, plate(big), web(big))}
            bearing_caps.append({k: round(v, 2) for k, v in cap.items()})
            nx, nz = 10 + 2 * i, 11 + 2 * i
            m.nonlinear_k(nx, _bearing_curve(cap["in"], cap["out"]))
            m.nonlinear_k(nz, _bearing_curve(cap["down"], cap["up"]))
            m.propertyset(nx, nk=nx)
            m.propertyset(nz, nk=nz)
            rows += [(2 * i + 1, pp, 1, pb, 1, nx), (2 * i + 2, pp, 3, pb, 3, nz)]
            tie_rows += [(4 * i + k + 1, pp, d, pb, d, 9) for k, d in enumerate((2, 4, 5, 6))]
        m.spring_group(GROUPS["bearing"], 10)
        m.spring_points(GROUPS["bearing"], rows)
        m.spring_group(GROUPS["bolt_ties"], 9)
        m.spring_points(GROUPS["bolt_ties"], tie_rows)
    if wl.items:
        wl.emit(q["k_weld"], q["k_weld_rot"])
    _LAST.update(welds=wl.names, weld_throats=dict(wl.throats), bearing=bearing, plastic=plastic)
    m.fix_lines(fixed)

    x_infl = {"bolts": a, "weld": 0.0, "tip": x_tip}[q["basis"]]
    couple = V * (x_tip - x_infl) / (2.0 * ybf) / bf
    loads = [(-V / (2.0 * ybf), tip_web, 13)]
    if couple:
        loads += [(-couple, tip_top, 11), (couple, tip_bot, 11)]
    m.line_loads(loads)
    if bearing or plastic:
        m.ramp(q["steps"], q["max_factor"])

    bolt_text = ("Bolts = beam elements (solid %.3f in) tied to the edges of octagonal %.4f in holes in the plate and "
                 "the beam web (spider r = %.3f / %.3f in); no clearance." % (dia, dh, r_hole, r_hole_w) if holes else
                 "Bolts = beam elements (solid %.3f in) with washer spiders r = %.3f in; no holes in the mesh."
                 % (dia, radius))
    info = {
        "groups": GROUPS, "support": q["support"], "bolt_y": bolt_y, "plate_y": y_pl, "spider_radius": radius,
        "welds": wl.info(),
        "options": {"bolt_model": q["bolt_model"], "holes": holes, "material": q["material"],
                    "steps": q["steps"] if bearing or plastic else 1,
                    "load_factor": q["max_factor"] if bearing or plastic else 1.0},
        "expected": {"V_total": V * (q["max_factor"] if bearing or plastic else 1.0), "bolt_shear_uniform": V / n,
                     "weld_uniform_kip_per_in": V / (y_pl[1] - y_pl[0])},
        "assumptions": [
            ("Bilinear steel E = 29000 ksi, Et = E/100: plate Fy = %g, beam %g, support %g ksi; plastic strain "
             "limit %g; bolts elastic." % (fy_p, fy_b, fy_s, q["strain_limit"])) if plastic else
            "Linear elastic steel E = 29000 ksi, nu = 0.3; shells on mid-surfaces (6-DOF).",
            ("Weld = springs k = %g kip/in per node and direction between the plate edge and the support "
             "mid-surface, rotations tied (k = %g kip-in/rad)." % (q["k_weld"], q["k_weld_rot"])) if weld_springs else
            "Weld = shared nodes along the plate edge on the support mid-surface.",
            bolt_text,
            ("Bolt bearing: nonlinear springs plate spider -> bolt in X and Z, R = Rult (1 - e^(-10 D))^0.55 "
             "(AISC IC curve, D_max 0.34 in); Rult = nominal min(bolt shear Fnv Ab, plate and web bearing "
             "2.4 d t Fu / tearout 1.2 lc t Fu) with lc in the direction of each branch; X and Z uncoupled; "
             "axial and rotations tied (k = %g)." % q["k_tie"]) if bearing else
            "Bolts rigid in bearing (no bearing deformation or tearout).",
            "Beam stub %.1f in; inflection point at %s (x = %.2f in)." % (x_tip, q["basis"], x_infl),
            "Support stub +/- %.1f in with fixed ends." % L,
        ] + (["Beam top cope %.2f x %.2f in (depth x length)." % (dc, ct)] if y_cope else [])
          + (["Load ramped in %d steps to %g x V." % (q["steps"], q["max_factor"])] if bearing or plastic else []),
    }
    if bearing:
        info["bearing_capacity"] = bearing_caps
    if plastic:
        info["strain_limit"] = q["strain_limit"]
    return m, info


def plo(case):
    """Post-processing batch: reactions, bolt shears (NODAL_FORCE-S = vertical), peak stresses."""
    g = GROUPS
    return "\n".join([
        "FILEECHO OPTION=FILE FILE='post.plg'", "FILELOG OPTION=FILE FILE='post.plg'",
        "CONTROL PROMPT=NO", "FILELIST OPTION=FILE FILE='post.pls'",
        "LOADPORTHOLE CREATE '%s.por'" % case, "RESPRANGE LOAD-STEP TSTART=LATEST",
        "ZONEMAX ZONENAME=WHOLE_MODEL TYPE=MAXIMUM NUMBER=1 VARIABLES=X-REACTION_SUM Y-REACTION_SUM Z-REACTION_SUM",
        "ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T Z-COORDINATE" % g["bolts"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=3 VARIABLES=EFFECTIVE_STRESS" % g["plate"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=3 VARIABLES=EFFECTIVE_STRESS" % g["beam_web"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=3 VARIABLES=EFFECTIVE_STRESS" % g["sup_flange"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=3 VARIABLES=EFFECTIVE_STRESS" % g["sup_web"],
    ] + (["ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["bearing"]] if _LAST["bearing"] else [])
      + (["ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=ACCUM_EFF_PLASTIC_STRAIN" % g[k]
          for k in ("plate", "beam_web", "sup_flange", "sup_web")] if _LAST["plastic"] else [])
      + weld_plo_lines(_LAST["welds"]) + [
        "QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Parse post.pls: reaction sums, bolt shears (node 1 of each bolt element), peak stresses."""
    import re
    out = {"bolt_shear_vertical": [], "bolt_shear_horizontal": [], "bolt_axial": [], "peaks": {}}
    bearing = []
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
            out["bolt_shear_vertical"].append(round(sv, 3))
            out["bolt_shear_horizontal"].append(round(t, 3))
        m = re.match(r"\s*Int point 1\s+(-?\d\.\d+E[+-]\d+)", s)
        if m and zone == "EG%d" % GROUPS["bearing"]:
            bearing.append(float(m.group(1)))
        m = re.match(r"\s*(-?\d\.\d+E[+-]\d+), time", s)
        if m and var:
            if var.endswith("REACTION_SUM"):
                out[var] = round(float(m.group(1)), 4)
            else:
                out["peaks"].setdefault("%s %s" % (zone, var), float(m.group(1)))
    if bearing:
        # Spring rows per bolt (bottom first): X (+ = bolt towards the plate free edge), Z (+ = bolt up).
        out["bearing_x"] = [round(v, 3) for v in bearing[0::2]]
        out["bearing_z"] = [round(v, 3) for v in bearing[1::2]]
        out["bearing_resultant"] = [round(math.hypot(x, z), 3) for x, z in zip(bearing[0::2], bearing[1::2])]
    welds = weld_forces(pls, _LAST["welds"], throats=_LAST.get("weld_throats"))
    if welds:
        out["welds"] = welds
    return out
