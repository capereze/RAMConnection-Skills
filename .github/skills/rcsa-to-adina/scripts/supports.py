"""Support blocks (B1): the member a connector bears on, interchangeable across the shear-connector families.

Every block builds the support stub, returns (x_face, fixed_lines) and uses the shared groups below; the face is
the mid-surface plane x = x_face the connector bolts/welds/bears on, its zone over the connector is the mapped
contact group `col_contact`. Local frame of the families: x along the beam from the support face, y up,
z across the beam web. Blocks: "column_flange" (W), "column_web" (W), "girder" (W, top flush, beam coped),
"hss_face" (rectangular HSS column, beam on one face). A new support is one new verified block here, then every
family that calls support_face() gets it.
"""
from aui import cells, unique_sorted

# Families must keep these ids for the support groups.
SUPPORT_GROUPS = {"sup_flange": 1, "sup_web": 2, "col_contact": 3}
GROUPS = SUPPORT_GROUPS


def _support_column_flange(m, sup, ycs, y_conn, zones, fine, coarse, L, zextra=(), conn_web=False):
    """Column W, beam on the flange (near flange mid-surface at x = -tf/2, web in z = 0). Each zone is a
    sorted z-station list, or (z-stations, (y0, y1)) when it covers only part of y_conn; the flange over
    the zone is a mapped contact group on that grid."""
    x1, x2 = -sup["tf"] / 2.0, -(sup["d"] - sup["tf"] / 2.0)
    zc = sup["bf"] / 2.0
    zones = [z if isinstance(z, tuple) else (z, tuple(y_conn)) for z in zones]
    if any(z[0] <= -zc or z[-1] >= zc for z, _ in zones):
        raise ValueError("Connector wider than the column flange")
    zs = unique_sorted([-zc, 0.0, zc] + list(zextra) + [z for zone, _ in zones for z in zone])
    fixed = []
    for yy in (-L, L):
        fixed += [m.line((x1, yy, za), (x1, yy, zb)) for za, zb in cells(zs)]
        fixed += [m.line((x2, yy, za), (x2, yy, zb)) for za, zb in ((-zc, 0.0), (0.0, zc))]
        fixed.append(m.line((x2, yy, 0.0), (x1, yy, 0.0)))
    e = 1e-6
    for ya, yb in cells(ycs):
        conn = y_conn[0] - e <= ya and yb <= y_conn[1] + e
        for za, zb in cells(zs):
            inside = any(z[0] - e <= za and zb <= z[-1] + e and yr[0] - e <= ya and yb <= yr[1] + e
                         for z, yr in zones)
            m.surf([(x1, ya, za), (x1, yb, za), (x1, yb, zb), (x1, ya, zb)],
                   GROUPS["col_contact"] if inside else GROUPS["sup_flange"], fine if conn else coarse, mapped=inside)
        for za, zb in ((-zc, 0.0), (0.0, zc)):
            m.surf([(x2, ya, za), (x2, yb, za), (x2, yb, zb), (x2, ya, zb)], GROUPS["sup_flange"], coarse)
        # conn_web: the whole web fine; a coarse web row next to the weld zone can leave a web surface with an odd
        # division count, which ADINA leaves unmeshed (seen on W16X89).
        m.surf([(x2, ya, 0.0), (x1, ya, 0.0), (x1, yb, 0.0), (x2, yb, 0.0)], GROUPS["sup_web"],
               fine if conn_web else coarse)
    return x1, fixed


def _support_column_web(m, sup, ycs, y_conn, zones, fine, coarse, L, zextra=()):
    """Column W, beam on the web (web mid-surface at x = -tw/2, flanges at z = +/-(d - tf)/2, x = -tw/2 +/- bf/2).
    Zones as in _support_column_flange; the web over a zone is the mapped contact group."""
    xw, zf, hb = -sup["tw"] / 2.0, (sup["d"] - sup["tf"]) / 2.0, sup["bf"] / 2.0
    zones = [z if isinstance(z, tuple) else (z, tuple(y_conn)) for z in zones]
    if any(z[0] <= -zf + sup["tf"] / 2.0 or z[-1] >= zf - sup["tf"] / 2.0 for z, _ in zones) or \
            any(abs(z) >= zf - sup["tf"] / 2.0 for z in zextra):
        raise ValueError("Connector or beam does not fit between the column flanges")
    zs = unique_sorted([-zf, 0.0, zf] + list(zextra) + [z for zone, _ in zones for z in zone])
    xs = [xw - hb, xw, xw + hb]
    fixed = []
    for yy in (-L, L):
        fixed += [m.line((xw, yy, za), (xw, yy, zb)) for za, zb in cells(zs)]
        for zz in (-zf, zf):
            fixed += [m.line((xa, yy, zz), (xb, yy, zz)) for xa, xb in cells(xs)]
    e = 1e-6
    for ya, yb in cells(ycs):
        conn = y_conn[0] - e <= ya and yb <= y_conn[1] + e
        for za, zb in cells(zs):
            inside = any(z[0] - e <= za and zb <= z[-1] + e and yr[0] - e <= ya and yb <= yr[1] + e
                         for z, yr in zones)
            m.surf([(xw, ya, za), (xw, yb, za), (xw, yb, zb), (xw, ya, zb)],
                   GROUPS["col_contact"] if inside else GROUPS["sup_web"], fine if conn else coarse, mapped=inside)
        for zz in (-zf, zf):
            for xa, xb in cells(xs):
                m.surf([(xa, ya, zz), (xb, ya, zz), (xb, yb, zz), (xa, yb, zz)], GROUPS["sup_flange"], coarse)
    return xw, fixed


def _support_girder(m, sup, beam_d, ys_conn, y_conn, zones, fine, coarse, L):
    """Girder W along z, top flush with the beam top (web mid-surface at x = -tw/2). ys_conn: y stations of the
    connection (inside the girder web); zones as in _support_column_flange (contact groups on the web)."""
    xw, hb = -sup["tw"] / 2.0, sup["bf"] / 2.0
    y_top = beam_d / 2.0 - sup["tf"] / 2.0
    y_bot = beam_d / 2.0 - sup["d"] + sup["tf"] / 2.0
    zones = [z if isinstance(z, tuple) else (z, tuple(y_conn)) for z in zones]
    if y_conn[1] >= y_top - sup["tf"] / 2.0 or y_conn[0] <= y_bot + sup["tf"] / 2.0:
        raise ValueError("Connector does not fit between the girder flanges")
    ys = unique_sorted([y_bot, y_top] + [y for y in ys_conn if y_bot < y < y_top])
    zs = unique_sorted([-L, 0.0, L] + [z for zone, _ in zones for z in zone])
    xs = [xw - hb, xw, xw + hb]
    fixed = []
    for zz in (-L, L):
        fixed += [m.line((xw, ya, zz), (xw, yb, zz)) for ya, yb in cells(ys)]
        for yy in (y_bot, y_top):
            fixed += [m.line((xa, yy, zz), (xb, yy, zz)) for xa, xb in cells(xs)]
    e = 1e-6
    for ya, yb in cells(ys):
        conn = y_conn[0] - e <= ya and yb <= y_conn[1] + e
        for za, zb in cells(zs):
            inside = any(z[0] - e <= za and zb <= z[-1] + e and yr[0] - e <= ya and yb <= yr[1] + e
                         for z, yr in zones)
            m.surf([(xw, ya, za), (xw, yb, za), (xw, yb, zb), (xw, ya, zb)],
                   GROUPS["col_contact"] if inside else GROUPS["sup_web"], fine if conn else coarse, mapped=inside)
    for yy in (y_bot, y_top):
        for za, zb in cells(zs):
            for xa, xb in cells(xs):
                m.surf([(xa, yy, za), (xb, yy, za), (xb, yy, zb), (xa, yy, zb)], GROUPS["sup_flange"], coarse)
    return xw, fixed


SUPPORTS = ("column_flange", "column_web", "girder", "hss_face")


def support_section(sup):
    """Support row with W-style keys for every block: an HSS row (a, b, t) also gets d = a (depth, along the beam),
    bf = b (face width), tf = tw = t, so the families' thickness lookups work unchanged."""
    if "tf" in sup or "t" not in sup:
        return sup
    return dict(sup, d=sup["a"], bf=sup["b"], tf=sup["t"], tw=sup["t"], hss=True)


def _support_hss_face(m, sup, ycs, y_conn, zones, fine, coarse, L, zextra=()):
    """Rectangular HSS column (axis y), beam on the face x = -t/2 (mid-surface); face width b, depth a along the
    beam, square mid-surface corners. Zones as in _support_column_flange (contact groups on the face); the rest of
    the face is sup_flange, side and back walls sup_web."""
    t = sup["t"]
    xf, xb, zw = -t / 2.0, -(sup["a"] - t / 2.0), (sup["b"] - t) / 2.0
    flat = zw - t                                  # keep connectors off the corner (mid-surface corner +/- t)
    zones = [z if isinstance(z, tuple) else (z, tuple(y_conn)) for z in zones]
    if any(z[0] < -flat or z[-1] > flat for z, _ in zones) or any(abs(z) > flat for z in zextra):
        raise ValueError("Connector wider than the flat of the HSS face (%.2f in)" % (2 * flat))
    zs = unique_sorted([-zw, 0.0, zw] + list(zextra) + [z for zone, _ in zones for z in zone])
    xs = [xb, xf]
    fixed = []
    for yy in (-L, L):
        fixed += [m.line((xf, yy, za), (xf, yy, zb)) for za, zb in cells(zs)]
        fixed += [m.line((xb, yy, za), (xb, yy, zb)) for za, zb in ((-zw, 0.0), (0.0, zw))]
        fixed += [m.line((xb, yy, zz), (xf, yy, zz)) for zz in (-zw, zw)]
    e = 1e-6
    for ya, yb in cells(ycs):
        conn = y_conn[0] - e <= ya and yb <= y_conn[1] + e
        for za, zb in cells(zs):
            inside = any(z[0] - e <= za and zb <= z[-1] + e and yr[0] - e <= ya and yb <= yr[1] + e
                         for z, yr in zones)
            m.surf([(xf, ya, za), (xf, yb, za), (xf, yb, zb), (xf, ya, zb)],
                   GROUPS["col_contact"] if inside else GROUPS["sup_flange"], fine if conn else coarse, mapped=inside)
        for za, zb in ((-zw, 0.0), (0.0, zw)):
            m.surf([(xb, ya, za), (xb, yb, za), (xb, yb, zb), (xb, ya, zb)], GROUPS["sup_web"], coarse)
        for zz in (-zw, zw):
            for xa, xc in cells(xs):
                m.surf([(xa, ya, zz), (xc, ya, zz), (xc, yb, zz), (xa, yb, zz)], GROUPS["sup_web"],
                       fine if conn else coarse)
    return xf, fixed


def support_face(m, q, sup, ycs, y_conn, zones, fine, coarse, L, zextra=(), beam_bf=0.0, beam_d=None):
    """Build the support named by q["support"] (default "column_flange"). beam_bf: beam flange width, checked
    against the clear distance between the column flanges (web support). Girder: top flush with the beam top
    (beam_d), the beam must be coped (see beam_cope)."""
    kind = q.get("support", "column_flange")
    if kind == "column_flange":
        return _support_column_flange(m, sup, ycs, y_conn, zones, fine, coarse, L, zextra)
    if kind == "column_web":
        if beam_bf / 2.0 >= (sup["d"] - sup["tf"]) / 2.0 - sup["tf"] / 2.0:
            raise ValueError("Beam flange does not fit between the column flanges (cope not modelled)")
        return _support_column_web(m, sup, ycs, y_conn, zones, fine, coarse, L, zextra)
    if kind == "girder":
        return _support_girder(m, sup, beam_d, ycs, y_conn, zones, fine, coarse, L)
    if kind == "hss_face":
        if not sup.get("hss"):
            raise ValueError("hss_face needs an HSS column (pass the row through support_section)")
        return _support_hss_face(m, sup, ycs, y_conn, zones, fine, coarse, L, zextra)
    raise ValueError("support must be one of %s (got %r)" % (", ".join(SUPPORTS), kind))


def contact_t(q, sup):
    """Thickness of the support contact zone: flange (column flange), web (column web, girder) or HSS wall."""
    return sup["tf"] if q.get("support", "column_flange") in ("column_flange", "hss_face") else sup["tw"]


def beam_cope(q, sup, beam_d, x_b0):
    """(y_cope, x_cope_end) of the top cope for a girder support (None, 0 otherwise). cope.depth / cope.length =
    RCSA Dc1 / Ct, Ct measured from the beam end (x_b0 from the support face)."""
    if q.get("support") != "girder":
        return None, 0.0
    cope = q.get("cope") or {}
    dc, ct = float(cope.get("depth", 0.0)), x_b0 + float(cope.get("length", 0.0))
    x_gf = -sup["tw"] / 2.0 + sup["bf"] / 2.0
    if dc <= sup["tf"] or ct <= x_gf:
        raise ValueError("Girder support needs a top cope deeper than the girder flange and reaching past its "
                         "overhang (%.2f in from the web face)" % x_gf)
    return beam_d / 2.0 - dc, ct
