"""Family: corner gusset, HSS brace slotted and welded, gusset welded to beam and column (RCSA GPlateCBB).

Single upper-right brace. Gusset in the beam/column web plane (z = 0); edges welded to the beam top flange and
to the column flange through stiff springs between coincident lines (gusset nodes kept separate with
NCOINCIDE=GROUP), so the interface forces (UFM Hb, Vb, Hc, Vc) are read from the spring forces. The HSS is
not modelled: the brace force is applied as uniform line loads on the two slot weld lines (length Lw at
+/- w from the brace axis). Beam web welded to the column flange (shear connection), beam far end free,
column ends fixed. Local frame: x along the beam from the column flange face, y up (beam centred on y = 0),
z across. Written with y along global Z.
"""
import math

from aui import AuiModel, cells, unique_sorted
from sections import lookup
from supports import _support_column_flange

GROUPS = {"sup_flange": 1, "sup_web": 2, "col_contact": 3, "beam_flange": 6, "beam_web": 7, "clip_angles": 15, "sp_plate": 16,
          "gusset": 20, "beam_x": 21, "beam_v": 22, "beam_z": 23, "col_x": 24, "col_v": 25, "col_z": 26,
          "col_rot": 27, "drill": 28, "angle_left": 30, "angle_right": 31, "bolts": 32, "bolts_col": 33, "contact_col": 34}

DEFAULTS = {
    "stub_length": 48.0,
    "support_half_length": 48.0,
    "mesh": 0.75,             # gusset and interfaces (default mesh size)
    "mesh_coarse": 1.5,
    "setback": 0.5,
    "chamfer_margin": 0.5,    # free edge clearance of the slot weld lines
    "k_weld": 1.0e4,          # kip/in per spring (stiff weld)
    "brace_extension": 12.0,  # double angles beyond the gusset end (load applied at their end)
    "k_rot": 1.0e6,           # kip-in/rad, clip-angle heel to gusset bending rotation
    "k_drill": 1.0e3,         # kip-in/rad per weld node, gusset drilling rotation to the member
    "k_contact": 10000.0,     # kip/in^3, clip angles on the column flange (compression only)
}

# Local DOF -> global DOF with the default rotation (X = x, Y = -z, Z = y).
DOF = {"x": 1, "v": 3, "z": 2}


def _line_hit(p, d, axis, value):
    """Parameter t where p + t d reaches coordinate axis (0 = x, 1 = y) = value."""
    return (value - p[axis]) / d[axis]


def _side(W, d, poly, extra, snap=1.0):
    """Panels between the strip edge points W (corner to chamfer) and the outline polyline poly, projecting
    each W[i] along d onto poly; extra = additional outline points (e.g. clip-angle ends).
    Returns the outline points used and the panel vertex lists (3 = triangle, 4 = quad)."""
    segs, cum = [], 0.0
    for a, b in zip(poly[:-1], poly[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        segs.append((a, b, cum, L))
        cum += L

    def param(pt):
        for a, b, c0, L in segs:
            u = ((pt[0] - a[0]) * (b[0] - a[0]) + (pt[1] - a[1]) * (b[1] - a[1])) / (L * L)
            q = (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]))
            if -1e-6 <= u <= 1 + 1e-6 and math.hypot(q[0] - pt[0], q[1] - pt[1]) < 1e-4:
                return c0 + u * L
        raise ValueError("point not on the gusset outline")

    def hit(p):
        best = None
        for a, b, c0, L in segs:
            ex, ey = b[0] - a[0], b[1] - a[1]
            den = d[0] * (-ey) + d[1] * ex
            if abs(den) < 1e-12:
                continue
            rx, ry = a[0] - p[0], a[1] - p[1]
            t = (rx * (-ey) + ry * ex) / den
            u = (d[0] * ry - d[1] * rx) / den
            if t > -1e-6 and -1e-6 <= u <= 1 + 1e-6 and (best is None or t < best[0]):
                best = (t, (a[0] + u * ex, a[1] + u * ey))
        if best is None:
            raise ValueError("strip edge projection misses the gusset outline")
        return best[1]

    Q = [hit(p) for p in W]
    # Projections close to an outline vertex snap to it (avoids slivers).
    for i, qq in enumerate(Q):
        v = min(list(poly) + list(extra), key=lambda v: math.hypot(v[0] - qq[0], v[1] - qq[1]))
        if math.hypot(v[0] - qq[0], v[1] - qq[1]) < snap:
            Q[i] = v
    pts = {}
    for p in list(poly) + list(extra) + Q:
        pts[round(param(p), 4)] = (round(p[0], 4), round(p[1], 4))
    order = sorted(pts)
    qpar = [round(param(qq), 4) for qq in Q]
    panels = []
    first = [pts[s] for s in order if s <= qpar[0] + 1e-6]
    if len(first) == 3:
        panels.append((W[0], first[0], first[1], first[2]))
    else:
        panels += [(W[0], a, b) for a, b in zip(first[:-1], first[1:])]
    for i in range(len(W) - 1):
        seg = [pts[s] for s in order if qpar[i] - 1e-6 <= s <= qpar[i + 1] + 1e-6]
        if len(seg) == 2:
            panels.append((W[i], seg[0], seg[1], W[i + 1]))
        else:
            panels += [(W[i], a, b) for a, b in zip(seg[:-1], seg[1:])]
            panels.append((W[i], seg[-1], W[i + 1]))
    return {"pts": [pts[s] for s in order], "panels": panels, "first": first,
            "Q": [(round(qq[0], 4), round(qq[1], 4)) for qq in Q]}


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    bm, col = lookup(q["beam"]["section"], sections_dir), lookup(q["column"]["section"], sections_dir)
    br, gs = q["brace"], q["gusset"]
    sec = lookup(br["section"], sections_dir)
    angles = br.get("type", "hss_slotted") == "double_angle"
    P, th = float(q["load"]["P"]), math.radians(br["angle"])
    h, coarse, L = q["mesh"], q["mesh_coarse"], q["support_half_length"]

    db, bf, tw, tfb = bm["d"], bm["bf"], bm["tw"], bm["tf"]
    ybf = (db - tfb) / 2.0
    x_b0, x_tip = (q["setback"] if q["setback"] >= 0.25 else 0.5), q["stub_length"]
    xf = -col["tf"] / 2.0
    tg, LH, LV = gs["t"], gs["LH"], gs["LV"]
    cc = q.get("column_connection", {"type": "welded"})
    clips = cc["type"] == "clip_angles"
    splate = cc["type"] == "single_plate"
    if clips:
        csec = lookup(cc["section"], sections_dir)
        tca = csec["t"]
        leg_c = max(csec["a"], csec["b"]) if cc.get("long_leg_on_column", True) else min(csec["a"], csec["b"])
        xg = tca / 2.0                     # gusset edge on the outstanding-leg mid-surface (legs against the column face)
    elif splate:
        xg = cc.get("gap", 1.5)            # gusset edge free, clear of the column face
    else:
        xg = xf
    if angles:
        bo = q["bolts"]
        leg_g, leg_o, ta = max(sec["a"], sec["b"]), min(sec["a"], sec["b"]), sec["t"]
        if not br.get("long_leg_on_gusset", True):
            leg_g, leg_o = leg_o, leg_g
        g = br.get("gage", leg_g - bo["lev"])
        w_lo, w_hi = g, leg_g - g          # heel on the -t side, bolt line on the brace axis (t = 0)
    else:
        wd = q["weld"]
        Lw, dp = wd["Lw"], wd.get("dp", 1.0)
        w_lo = w_hi = (max(sec["a"], sec["b"]) - sec["t"]) / 2.0

    es, et = (math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))
    wp = (-col["d"] / 2.0 + br.get("wp", [0, 0])[0], br.get("wp", [0, 0])[1])
    P_at = lambda s, o: (wp[0] + s * es[0] + o * et[0], wp[1] + s * es[1] + o * et[1])

    # Gusset polygon: beam weld O1-A on y = ybf, column weld O2-C on x = xf, free edges A-B, B-D (chamfer
    # perpendicular to the brace through the plate end), D-C, O2-O1 (beam setback, no flange below).
    O1, A = (max(x_b0, xg), ybf), (x_b0 + LH, ybf)
    O2, C = (xg, ybf), (xg, ybf + LV)
    m0 = q["chamfer_margin"]
    s_end = min(_line_hit(P_at(0, w_hi), es, 1, C[1] - m0), _line_hit(P_at(0, -w_lo), es, 0, A[0] - m0))
    if angles:
        s_bolts = [s_end - bo["leh_gusset"] - i * bo["pitch"] for i in range(int(bo["n"]))][::-1]
        T = [s_bolts[0] - bo["leh_angle"]] + s_bolts + [s_end]
    else:
        T = [s_end - dp - Lw, s_end - dp, s_end]
    key_T = list(T)
    extra_c = []
    if clips:
        yc = cc.get("y_center", ybf + LV / 2.0)
        ya0, ya1 = yc - cc["length"] / 2.0, yc + cc["length"] / 2.0
        rows = [yc + (i - (cc["nrow"] - 1) / 2.0) * cc["pitch"] for i in range(int(cc["nrow"]))]
        extra_c = [(xg, ya0), (xg, ya1)]
    # Outline corners and clip ends projected (across the brace) onto the strip become strip stations, so the
    # side panels between consecutive stations are quads (long thin triangles fail to mesh).
    for X in [A, C] + extra_c:
        s = (X[0] - wp[0]) * es[0] + (X[1] - wp[1]) * es[1]
        if T[0] + 0.3 < s < T[-1] - 0.3 and all(abs(s - t) > 0.3 for t in T):
            T = sorted(T + [s])
    Wm = [P_at(s, -w_lo) for s in T]
    Wp = [P_at(s, w_hi) for s in T]
    Mx = [P_at(s, 0) for s in T]
    Me = Mx[-1]
    # Chamfer end points on the right edge (B) and top edge (D).
    B = (A[0], Me[1] + (A[0] - Me[0]) * et[1] / et[0])
    D = (Me[0] + (C[1] - Me[1]) * et[0] / et[1], C[1])
    Gm = (Wm[0][0] - (Wm[0][1] - ybf) * es[0] / es[1], ybf)     # strip edge -t extended back to the beam edge
    Gp = (xg, Wp[0][1] - (Wp[0][0] - xg) * es[1] / es[0])       # strip edge +t extended back to the column edge
    checks = {"B on right edge": ybf < B[1] < C[1], "D on top edge": xg < D[0] < A[0],
              "Gm on beam weld": O1[0] < Gm[0] < A[0], "Gp on column weld": O2[1] < Gp[1] < C[1],
              "brace connection inside gusset": Wm[0][1] > ybf and Wp[0][0] > xg}
    # Column edge stations: clip-angle ends (springs gusset -> angle heel line there).
    if clips and (ya0 <= ybf or ya1 >= C[1]):
        checks["clip angles within the gusset column edge"] = False
    bad = [k for k, v in checks.items() if not v]
    if bad:
        raise ValueError("Unsupported gusset geometry (%s); adjust LH/LV or the brace connection" % ", ".join(bad))

    # Side panels: each strip-edge point projected across the brace onto the outline (beam side: Gm-A-B along
    # -et, column side: Gp-C-D along +et); the last projections are B and D (chamfer).
    k = len(T) - 1
    side_b = _side(Wm, (-et[0], -et[1]), [Gm, A, B], [])
    side_c = _side(Wp, et, [Gp, C, D], [p for p in extra_c if p[1] > Gp[1]])
    # Corner region outline Gp -> (column edge down) -> O2 -> O1 -> Gm. K = interior point on the brace axis a
    # few inches from where the axis meets that outline: quads K-Gm-Wm0-Mx0 and K-Mx0-Wp0-Gp, triangles from K
    # to the short outline segments (keeps every panel compact; long slivers fail to mesh).
    mid = [Gp] + sorted([p for p in extra_c if p[1] < Gp[1] - 1e-3], key=lambda p: -p[1]) + [O2] + \
        ([O1] if O1 != O2 else []) + [Gm]
    Gx = _side([Mx[0]], (-es[0], -es[1]), mid, [], snap=0.0)["Q"][0]
    dK = min(0.4 * math.hypot(Mx[0][0] - Gx[0], Mx[0][1] - Gx[1]), 3.0)
    K = (Gx[0] + dK * es[0], Gx[1] + dK * es[1])
    E = sorted({(xg, round(p[1], 4)) for p in [O2, Gp, C] + extra_c +
                [p for p in side_c["pts"] if abs(p[0] - xg) < 1e-6]}, key=lambda p: p[1])
    EB = sorted({(round(p[0], 4), ybf) for p in [O1, Gm, A] + side_b["pts"]
                 if abs(p[1] - ybf) < 1e-6 and p[0] >= O1[0] - 1e-6})

    m = AuiModel("RCSA GP CBB %s %s P=%g" % (q["beam"]["section"], br["section"], P), default_mesh=h)
    G = 1                                   # tag: gusset points separate from the coincident flange points
    gp = lambda pt: (pt[0], pt[1], 0.0)
    # Even subdivisions everywhere: 4-node free-form meshing of a panel needs an even boundary count.
    nd = lambda a, b: 2 * max(1, int(round(math.hypot(b[0] - a[0], b[1] - a[1]) / (2.0 * h))))

    # Interface lines first, same orientation and subdivision on both sides.
    inter = {"beam": [], "col": []}
    for a, b in cells(EB):
        n = nd(a, b)
        inter["beam"].append((m.line(gp(a), gp(b), ndiv=n, tag=G), m.line(gp(a), gp(b), ndiv=n)))
    for a, b in cells(E):
        n = nd(a, b)
        lg = m.line(gp(a), gp(b), ndiv=n, tag=G)
        if not splate and (not clips or (ya0 - 1e-6 <= a[1] and b[1] <= ya1 + 1e-6)):
            inter["col"].append((lg, m.line(gp(a), gp(b), ndiv=n)))

    # Gusset surfaces (quads and triangles with a repeated point), all tagged.
    tri = lambda a, b, c: [gp(a), gp(b), gp(c), gp(c)]
    quad = lambda a, b, c, d: [gp(a), gp(b), gp(c), gp(d)]
    gpanels = []
    first = side_c["first"]
    chain = [Wp[0], Gp]                     # strip edge extension from Wp[0] back to the column edge
    if len(first) > 3:
        # Outline points between Gp and the first projection: quads towards the strip edge extension Gp-Wp[0]
        # (a fan from Wp[0] gives long thin triangles that fail to mesh).
        Y = [Gp] + [P_at((b[0] - wp[0]) * es[0] + (b[1] - wp[1]) * es[1], w_hi) for b in first[1:-1]] + [Wp[0]]
        gpanels.append(tri(Gp, first[1], Y[1]))
        gpanels += [quad(Y[j], first[j], first[j + 1], Y[j + 1]) for j in range(1, len(first) - 1)]
        side_c["panels"] = side_c["panels"][len(first) - 1:]
        chain = Y[::-1]
    gpanels.append(quad(K, Gm, Wm[0], Mx[0]))
    if len(chain) == 2:
        gpanels.append(quad(K, Mx[0], Wp[0], Gp))
    else:
        gpanels += [tri(Mx[0], a, b) for a, b in zip(chain[:-1], chain[1:])] + [tri(K, Mx[0], Gp)]
    gpanels += [tri(K, a, b) for a, b in zip(mid[:-1], mid[1:])]
    for i in range(k):
        gpanels += [quad(Wm[i], Wm[i + 1], Mx[i + 1], Mx[i]), quad(Mx[i], Mx[i + 1], Wp[i + 1], Wp[i])]
    for sd in (side_b, side_c):
        gpanels += [tri(*t) if len(t) == 3 else quad(*t) for t in sd["panels"]]
    for c in gpanels:
        for a, b in zip(c, c[1:] + c[:1]):
            if a != b:
                m.line(a, b, ndiv=nd(a, b), tag=G)
        m.surf(c, GROUPS["gusset"], tag=G)

    # Column (flange grid through the beam web edge and the gusset column weld or the clip-angle contact zone).
    if clips:
        zt = unique_sorted([-(tg / 2.0 + leg_c), -cc["gage"] / 2.0, 0.0, cc["gage"] / 2.0, tg / 2.0 + leg_c])
        yas = [p[1] for p in E if ya0 - 1e-6 <= p[1] <= ya1 + 1e-6]
        ycs = unique_sorted([-L, L, -ybf, ybf] + yas)
        # Same explicit subdivisions on the clip-angle plate and the column contact zone (mapped, paired grids).
        for xx in (xg, xf):
            for y0, y1 in cells(yas):
                for z in zt:
                    m.line((xx, y0, z), (xx, y1, z), ndiv=nd((0, y0), (0, y1)))
            for y in yas:
                for z0, z1 in cells(zt):
                    m.line((xx, y, z0), (xx, y, z1), ndiv=nd((0, z0), (0, z1)))
        x_face, fixed = _support_column_flange(m, col, ycs, [-ybf, ya1], [(zt, (ya0, ya1))], None, coarse, L,
                                               conn_web=True)
        # Outstanding legs of both clip angles as one plate on x = xg (heel line z = 0 = gusset edge line).
        for y0, y1 in cells(yas):
            for z0, z1 in cells(zt):
                m.surf([(xg, y0, z0), (xg, y1, z0), (xg, y1, z1), (xg, y0, z1)], GROUPS["clip_angles"], mapped=True)
    elif splate:
        # Single plate on the -z face of the gusset, welded to the column flange (plate edge on the flange
        # mid-surface), one bolt line at x = a through plate and gusset (single shear).
        tsp = cc["t"]
        zp = -(tg / 2.0 + tsp / 2.0)
        hsp = (cc["nrow"] - 1) * cc["pitch"] + 2.0 * cc["lev"]
        ysc = cc.get("y_center", ybf + LV / 2.0)
        rows = [ysc + (i - (cc["nrow"] - 1) / 2.0) * cc["pitch"] for i in range(int(cc["nrow"]))]
        ysp = unique_sorted([ysc - hsp / 2.0, ysc + hsp / 2.0] + rows)
        if ysp[0] <= ybf or ysp[-1] >= C[1] or cc["a"] <= xg:
            raise ValueError("Single plate outside the gusset column edge or bolts outside the gusset")
        ycs = unique_sorted([-L, L, -ybf, ybf] + ysp)
        x_face, fixed = _support_column_flange(m, col, ycs, [-ybf, ysp[-1]], [], None, coarse, L, zextra=[zp])
        for x0, x1 in cells([x_face, cc["a"], cc["a"] + cc["leh"]]):
            for y0, y1 in cells(ysp):
                m.surf([(x0, y0, zp), (x1, y0, zp), (x1, y1, zp), (x0, y1, zp)], GROUPS["sp_plate"])
    else:
        ycs = unique_sorted([-L, L, -ybf, ybf] + [p[1] for p in E])
        # conn_web: the column web shares the z = 0 flange line with the gusset weld (same subdivision needed).
        x_face, fixed = _support_column_flange(m, col, ycs, [-ybf, C[1]], [], None, coarse, L, conn_web=True)

    # Beam: web from the column flange (welded), flanges from the setback.
    xs = unique_sorted([x_b0, x_tip] + [p[0] for p in EB])
    zf = [-bf / 2.0, 0.0, bf / 2.0]
    for x0, x1 in cells(xs):
        for yy in (-ybf, ybf):
            for z0, z1 in cells(zf):
                m.surf([(x0, yy, z0), (x1, yy, z0), (x1, yy, z1), (x0, yy, z1)], GROUPS["beam_flange"],
                       None if x1 <= A[0] + 1e-6 else coarse)
    for x0, x1 in cells(unique_sorted([x_face] + xs)):
        m.surf([(x0, -ybf, 0.0), (x1, -ybf, 0.0), (x1, ybf, 0.0), (x0, ybf, 0.0)], GROUPS["beam_web"],
               None if x1 <= A[0] + 1e-6 else coarse)
    tip_web = [m.line((x_tip, -ybf, 0.0), (x_tip, ybf, 0.0))]
    tip_top = [m.line((x_tip, ybf, z0), (x_tip, ybf, z1)) for z0, z1 in cells(zf)]
    tip_bot = [m.line((x_tip, -ybf, z0), (x_tip, -ybf, z1)) for z0, z1 in cells(zf)]

    m.material_elastic(1)
    fy = q.get("gusset_fy")
    if fy:
        m.material_bilinear(2, fy)
    for name, t in (("sup_flange", col["tf"]), ("sup_web", col["tw"]), ("beam_flange", tfb), ("beam_web", tw)):
        m.shell_group(GROUPS[name], t)
    # 6-DOF shells (rigid-link spiders need them); with plasticity and no spiders on the gusset, STANDARD shells
    # converge where the 6-DOF ones diverge as soon as the weld ends yield.
    std = bool(fy) and not angles and not splate
    m.shell_group(GROUPS["gusset"], tg, material=2 if fy else 1, shelltype=None if std else "6DOF", ncoincide="GROUP")
    if clips:
        m.shell_group(GROUPS["clip_angles"], tca)
        m.shell_group(GROUPS["col_contact"], col["tf"])
    if splate:
        m.shell_group(GROUPS["sp_plate"], tsp)

    kw = q["k_weld"]
    # Nonlinear (linear-symmetric) curve: linear spring groups give no ELASTIC_FORCE output.
    m.nonlinear_k(1, [(-1.0, -kw), (0.0, 0.0), (1.0, kw)])
    m.propertyset(1, nk=1)
    for key in ("beam", "col"):
        if not inter[key]:
            continue
        for comp, dof in DOF.items():
            gid = GROUPS["%s_%s" % (key, comp)]
            m.spring_group(gid, 1)
            m.spring_lines(gid, [(i, lg, dof, lf, dof, 1) for i, (lg, lf) in enumerate(inter[key], start=1)])
    # Gusset drilling rotation (global Y) tied to the member along the welds: otherwise those 6-DOF nodes keep an
    # almost free drilling DOF (singular pivot).
    if not std:
        m.propertyset(4, k=q["k_drill"])
        m.spring_group(GROUPS["drill"], 4)
        drill_rows = [lines for key in ("beam", "col") for lines in inter[key]]
        m.spring_lines(GROUPS["drill"], [(i, lg, 5, lf, 5, 4) for i, (lg, lf) in enumerate(drill_rows, start=1)])
    if clips:
        # Gusset bending rotation = angle heel rotation (about the vertical, global DOF 6).
        m.propertyset(2, k=q["k_rot"])
        m.spring_group(GROUPS["col_rot"], 2)
        m.spring_lines(GROUPS["col_rot"], [(i, lg, 6, lf, 6, 2) for i, (lg, lf) in enumerate(inter["col"], start=1)])
        kc = q["k_contact"]
        m.nonlinear_k(3, [(1.0, 1.0e-5 * kc), (0.0, 0.0), (-1.0, -kc)])
        m.propertyset(3, nk=3, area=True)
        m.spring_group(GROUPS["contact_col"], 3)
        m.elfaceset_group(1, GROUPS["clip_angles"])
        m.elfaceset_group(2, GROUPS["col_contact"])
        m.spring_elfacesets(GROUPS["contact_col"], [(1, 1, 1, 2, 1, 3)])
        off, bl = 0.05, []
        # Bolt rows are not mesh lines (the heel line must match the gusset edge): spiders reach the nearest nodes.
        rad = round(max(cc["dia"] / 2.0 + 0.175, 0.75 * h), 3)
        for y in rows:
            for z in (-cc["gage"] / 2.0, cc["gage"] / 2.0):
                a, b = (xg + off, y, z), (x_face - off, y, z)
                bl.append(m.line(a, b))
                m.spider(m.p(*a), GROUPS["clip_angles"], rad)
                m.spider(m.p(*b), GROUPS["col_contact"], rad)
        m.bolt_beams(GROUPS["bolts_col"], 1, cc["dia"], bl, orient=(0.0, 0.0, 1.0))
    if splate:
        # Bolt axis along global Y; orient = global Z so NODAL_FORCE-S is vertical and -T horizontal (X).
        off, bl = 0.05, []
        for y in rows:
            a, b = (cc["a"], y, zp + off), (cc["a"], y, -off)
            bl.append(m.line(a, b))
            m.spider(m.p(*a), GROUPS["sp_plate"], round(cc["dia"] / 2.0 + 0.175, 3))
            m.spider(m.p(*b), GROUPS["gusset"], round(max(cc["dia"] / 2.0 + 0.175, 0.75 * h), 3))
        m.bolt_beams(GROUPS["bolts_col"], 1, cc["dia"], bl, orient=(0.0, 0.0, 1.0))
    m.fix_lines(fixed)

    bolts_out = []
    if angles:
        # Double angle: attached legs at z = +/- za (heel at t = -w_lo), outstanding legs on the heel line,
        # 2 bolt elements per bolt (left angle -> gusset -> right angle), load at the far angle ends.
        za = tg / 2.0 + ta / 2.0
        s_load = s_end + q["brace_extension"]
        sa = T[:-1] + [s_end, s_load]
        ta_st = [-w_lo, 0.0, w_hi]
        ends = []
        for side, grp in ((-1.0, "angle_left"), (1.0, "angle_right")):
            z0 = side * za
            pt = lambda s, t, z: (P_at(s, t)[0], P_at(s, t)[1], z)
            for s0, s1 in cells(sa):
                for t0, t1 in cells(ta_st):
                    m.surf([pt(s0, t0, z0), pt(s1, t0, z0), pt(s1, t1, z0), pt(s0, t1, z0)], GROUPS[grp])
                zo = side * (za + leg_o - ta / 2.0)
                m.surf([pt(s0, -w_lo, z0), pt(s1, -w_lo, z0), pt(s1, -w_lo, zo), pt(s0, -w_lo, zo)], GROUPS[grp])
            ends += [m.line(pt(s_load, t0, z0), pt(s_load, t1, z0)) for t0, t1 in cells(ta_st)]
            ends.append(m.line(pt(s_load, -w_lo, z0), pt(s_load, -w_lo, side * (za + leg_o - ta / 2.0))))
            m.shell_group(GROUPS[grp], ta)
        off, bl = 0.05, []
        for s in s_bolts:
            x, y = P_at(s, 0.0)
            a, b, c = (x, y, -za + off), (x, y, off), (x, y, za - off)
            bl += [m.line(a, b), m.line(b, c)]
            for pnt, grp in ((a, "angle_left"), (b, "gusset"), (c, "angle_right")):
                m.spider(m.p(*pnt), GROUPS[grp], round(bo["dia"] / 2.0 + 0.175, 3))
        m.bolt_beams(GROUPS["bolts"], 1, bo["dia"], bl, orient=(0.0, 0.0, 1.0))
        f = P / (2.0 * (leg_g + leg_o - ta / 2.0))
        loads = [(f * es[0], ends, 11), (f * es[1], ends, 13)]
        bolts_out = s_bolts
    else:
        # Brace tension pulls the slot welds along +es: global X = x, global Z = y.
        i0, i1 = T.index(key_T[0]), T.index(key_T[1])
        weld_lines = [m.line(gp(W[i]), gp(W[i + 1]), tag=G) for W in (Wm, Wp) for i in range(i0, i1)]
        f = P / (2.0 * Lw)
        loads = [(f * es[0], weld_lines, 11), (f * es[1], weld_lines, 13)]
    # Frame forces at the beam stub end: R (gravity reaction, down) with a tip couple so that M = 0 at the
    # column face, Ab (beam axial at the connection, tension +) split between the flanges.
    fr = q.get("frame", {})
    R, Ab = float(fr.get("R", 0.0)), float(fr.get("Ab", 0.0))
    if R:
        fc = R * x_tip / (2.0 * ybf) / bf
        loads += [(-R / (2.0 * ybf), tip_web, 13), (-fc, tip_top, 11), (fc, tip_bot, 11)]
    if Ab:
        loads += [(Ab / 2.0 / bf, tip_top + tip_bot, 11)]
    m.line_loads(loads)
    m.ramp(q.get("steps", 20 if fy else (10 if clips else 1)))

    # UFM reference (AISC, theta from the vertical): beta_bar = column weld centroid, alpha_bar from the geometry.
    eb, ec = db / 2.0, col["d"] / 2.0
    tv = math.tan(math.pi / 2.0 - th)
    beta = LV / 2.0
    alpha = eb * tv - ec + beta * tv
    r = math.hypot(alpha + ec, beta + eb)
    if angles:
        whit = 2.0 * (s_bolts[-1] - s_bolts[0]) * math.tan(math.radians(30.0))
    else:
        whit = 2.0 * Lw * math.tan(math.radians(30.0)) + w_lo + w_hi
    info = {
        "groups": GROUPS, "gusset_polygon": [O1, A, B, D, C, O2],
        "brace_stations": {"T": T, "w_lo": w_lo, "w_hi": w_hi, "bolts_s": bolts_out},
        "expected": {"P": P, "P_x": P * es[0], "P_y": P * es[1],
                     "UFM": {"alpha_bar": alpha, "beta_bar": beta, "alpha_actual": x_b0 + LH / 2.0,
                             "Hb": alpha / r * P, "Vb": eb / r * P, "Hc": beta / r * P, "Vc": ec / r * P},
                     "whitmore_width": whit, "whitmore_stress": P / (whit * tg)},
        "assumptions": [
            "Linear elastic steel; 6-DOF shells on mid-surfaces; gusset %.3f in, LH = %.2f, LV = %.2f in, chamfer "
            "perpendicular to the brace through the plate end." % (tg, LH, LV),
            "Gusset welds = stiff springs (%g kip/in per node, X/Y/Z) between coincident gusset and flange lines." % kw,
            ("Brace 2%s (%g deg), angles modelled %.1f in beyond the gusset, %d bolts %.3f in at %.2f in pitch "
             "(2 shear planes), P = %g kip at the angle ends." % (br["section"], br["angle"], q["brace_extension"],
                                                              len(bolts_out), bo["dia"], bo["pitch"], P))
            if angles else
            ("Brace (%s, %g deg) not modelled: P = %g kip as uniform loads on two slot welds of %.2f in at +/- %.2f in."
             % (br["section"], br["angle"], P, Lw, w_hi)),
            "Beam web welded to the column flange; beam stub %.1f in, far end free; column stub +/- %.1f in fixed."
            % (x_tip, L),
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
    for k in ("beam_x", "beam_v", "beam_z", "col_x", "col_v", "col_z"):
        lines.append("ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE X-COORDINATE Z-COORDINATE" % g[k])
    lines.append("ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T" % g["bolts"])
    lines.append("ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T" % g["bolts_col"])
    lines.append("ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["contact_col"])
    for k in ("gusset", "beam_web", "sup_flange"):
        lines.append("ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g[k])
    lines.append("ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=ACCUM_EFF_PLASTIC_STRAIN" % g["gusset"])
    return "\n".join(lines + ["QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Interface forces and moments on the beam/column per edge (spring force = k (u_flange - u_gusset) acts on the
    gusset; the member receives the opposite). Moments about the weld-line centre, counter-clockwise positive
    in the elevation with the column on the left (global X right, Z up)."""
    import re
    names = {"EG%d" % GROUPS[k]: k for k in ("beam_x", "beam_v", "beam_z", "col_x", "col_v", "col_z")}
    sums = {k: 0.0 for k in names.values()}
    pos = {k: [] for k in names.values()}
    out = {"peaks": {}, "bolt_plane_shear": [], "col_bolt_axial": [], "col_bolt_shear_v": [],
           "col_contact_total": 0.0}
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
            out["bolt_plane_shear"].append(round((sv * sv + t * t) ** 0.5, 3))
        elif m and zone == "EG%d" % GROUPS["bolts_col"]:
            out["col_bolt_axial"].append(round(float(m.group(1)), 3))
            out["col_bolt_shear_v"].append(round(float(m.group(2)), 3))
            out.setdefault("col_bolt_shear_t", []).append(round(float(m.group(3)), 3))
        m = re.match(r"\s*Int point 1\s+(-?\d\.\d+E[+-]\d+)(?:\s+(-?\d\.\d+E[+-]\d+)\s+(-?\d\.\d+E[+-]\d+))?", s)
        if m and zone in names:
            sums[names[zone]] += float(m.group(1))
            if m.group(2):
                pos[names[zone]].append((float(m.group(1)), float(m.group(2)), float(m.group(3))))
        elif m and zone == "EG%d" % GROUPS["contact_col"] and float(m.group(1)) < 0:
            out["col_contact_total"] += float(m.group(1))
        m = re.match(r"\s*(-?\d\.\d+E[+-]\d+), time", s)
        if m and var:
            if var.endswith("REACTION_SUM"):
                out[var] = round(float(m.group(1)), 4)
            else:
                out["peaks"].setdefault("%s %s" % (zone, var), float(m.group(1)))
    # Force from the gusset onto the beam / column = -(spring sums).
    out["interface_on_beam"] = {"H": round(-sums["beam_x"], 2), "V": round(-sums["beam_v"], 2),
                                "out_of_plane": round(-sums["beam_z"], 3)}
    out["interface_on_column"] = {"H": round(-sums["col_x"], 2), "V": round(-sums["col_v"], 2),
                                  "out_of_plane": round(-sums["col_z"], 3)}
    if pos["beam_v"]:
        xs = [p[1] for p in pos["beam_v"]]
        xc = (min(xs) + max(xs)) / 2.0
        mb = sum((x - xc) * -f for f, x, _ in pos["beam_v"])
        out["interface_on_beam"].update({"M": round(mb, 1), "x_centre": round(xc, 3),
                                         "e_V": round(mb / -sums["beam_v"], 2) if sums["beam_v"] else None})
    if pos["col_x"]:
        zs = [p[2] for p in pos["col_x"]]
        zc = (min(zs) + max(zs)) / 2.0
        mc = sum((z - zc) * f for f, _, z in pos["col_x"])
        out["interface_on_column"].update({"M": round(mc, 1), "z_centre": round(zc, 3),
                                           "e_H": round(mc / -sums["col_x"], 2) if sums["col_x"] else None})
    out["col_contact_total"] = round(out["col_contact_total"], 2)
    out["col_bolt_axial_sum"] = round(sum(out["col_bolt_axial"]), 2)
    out["col_bolt_shear_v_sum"] = round(sum(out["col_bolt_shear_v"]), 2)
    out["col_bolt_shear_t_sum"] = round(sum(out.get("col_bolt_shear_t", [])), 2)
    if not any(sums[k] for k in ("col_x", "col_v", "col_z")) and out["col_bolt_shear_v"]:
        # Single plate: the column side is reached only through the plate bolts (S = vertical, T = horizontal).
        out["interface_on_column"] = {"H": abs(out["col_bolt_shear_t_sum"]), "V": abs(out["col_bolt_shear_v_sum"]),
                                      "source": "plate bolts"}
    return out
