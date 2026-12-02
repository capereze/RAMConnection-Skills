"""Family: unstiffened seated connection, all bolted, beam to column flange (RCSA Bentley.AISC.USeatBCF).

Seat angle under the beam bottom flange (vertical leg bolted to the column flange, outstanding leg bolted
to the bottom flange) plus a top angle on the top flange for stability. Local frame: x along the beam from
the column flange face, y up (beam centred on y = 0), z across. Written with y along global Z.
"""
from aui import AuiModel, cells, unique_sorted
from sections import lookup
from supports import support_face, contact_t, support_section
from welds import Welds, forces as weld_forces, plo_lines as weld_plo_lines

# 1-3 are supports.SUPPORT_GROUPS.
GROUPS = {"sup_flange": 1, "sup_web": 2, "col_contact": 3, "seat_v": 4, "seat_h": 5, "top_v": 6, "top_h": 7,
          "beam_flange": 8, "beam_bearing": 9, "beam_web": 10, "bolts_seat_col": 11, "bolts_seat_beam": 12,
          "bolts_top_col": 13, "bolts_top_beam": 14, "contact_col": 15, "bearing": 16, "weld_strip": 17}

DEFAULTS = {
    "setback": 0.5,
    "stub_length": 36.0,
    "support_half_length": 36.0,
    "basis": "beam_end",      # inflection (M = 0) at the beam end (simple beam), "support" or "tip"
    "mesh_fine": 0.5,
    "mesh_coarse": 1.0,
    "bolt_offset": 0.05,
    "k_contact": 10000.0,     # kip/in^3, compression only (seat bearing and legs on the column)
    "steps": 10,
    "k_weld": 1.0e4,          # kip/in per weld node and direction (angles welded to the column)
    "k_weld_rot": 1.0e3,      # kip-in/rad per weld node
}

_LAST = {"welds": []}         # weld names of the last build (read by plo; validate.py restores them for summarize)


def _legs(sec, short_on_beam):
    a, b = max(sec["a"], sec["b"]), min(sec["a"], sec["b"])
    return (a, b) if short_on_beam else (b, a)      # (vertical leg, outstanding leg)


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    bm, sup = lookup(q["beam"]["section"], sections_dir), support_section(lookup(q["column"]["section"], sections_dir))
    sa, ta = q["seat"], q["top"]
    seat, top = lookup(sa["section"], sections_dir), lookup(ta["section"], sections_dir)
    V = float(q["load"]["V"])
    weld_seat, weld_top = sa.get("welded_col", False), ta.get("welded_col", False)
    off, fine, coarse, L = q["bolt_offset"], q["mesh_fine"], q["mesh_coarse"], q["support_half_length"]

    d, bf, tw, tfb = bm["d"], bm["bf"], bm["tw"], bm["tf"]
    ybf = (d - tfb) / 2.0
    x_b0, x_tip = (q["setback"] if q["setback"] >= 0.25 else 0.5), q["stub_length"]

    # Seat: heel at the column face / beam underside; legs as mid-surfaces.
    ts = seat["t"]
    sv, sh = _legs(seat, sa.get("short_leg_on_beam", True))
    xs_h, ys_h = ts / 2.0, -d / 2.0 - ts / 2.0
    ys_toe = -d / 2.0 - sv
    s_rows = [] if weld_seat else [ys_toe + sa["lev"] + i * sa["pitch"] for i in range(int(sa["nrow"]))]
    x_sb = sh - sa["leh_beam"]                     # seat-to-beam bolt line (from the outstanding toe)
    # Top angle.
    tt = top["t"]
    tv, th = _legs(top, ta.get("short_leg_on_beam", True))
    xt_h, yt_h = tt / 2.0, d / 2.0 + tt / 2.0
    yt_toe = d / 2.0 + tv
    y_tb = None if weld_top else yt_toe - ta["lev"]   # top-to-column bolt row (from the vertical toe)
    x_tb = th - ta["leh_beam"]                     # top-to-beam bolt line (from the outstanding toe)
    if x_sb - x_b0 < 0.75 or x_tb - x_b0 < 0.75:
        raise ValueError("Beam-side bolts too close to the beam end")
    if s_rows and s_rows[-1] > ys_h - 0.75:
        raise ValueError("Seat bolt rows do not fit in the vertical leg")

    c_s, c_t = sa["length"], ta["length"]
    gages = [sa["gage_beam"] / 2, ta["gage_beam"] / 2] + ([] if weld_seat else [sa["gage_col"] / 2]) + \
        ([] if weld_top else [ta["gage_col"] / 2])
    zall = unique_sorted([0.0] + [s * v for s in (-1, 1) for v in [c_s / 2, c_t / 2, bf / 2] + gages])
    z_seat = [z for z in zall if abs(z) <= c_s / 2 + 1e-6]
    z_top = [z for z in zall if abs(z) <= c_t / 2 + 1e-6]
    z_bf = [z for z in zall if abs(z) <= bf / 2 + 1e-6]
    xs_beam = unique_sorted([x_b0, x_sb, sh, x_tb, th, x_tip])
    x_seat = unique_sorted([xs_h] + [x for x in xs_beam if x <= sh + 1e-6])
    x_top = unique_sorted([xt_h] + [x for x in xs_beam if x <= th + 1e-6])
    y_seat = unique_sorted([ys_toe, ys_h] + s_rows)
    y_top = unique_sorted([yt_h, yt_toe] + ([] if weld_top else [y_tb]))

    m = AuiModel("RCSA US %s %s to %s V=%g kip" % ("BCW" if q.get("support") == "column_web" else "BCF",
                                                 q["beam"]["section"], q["column"]["section"], V),
                 default_mesh=fine if (weld_seat or weld_top) else coarse)
    ycs = unique_sorted([-L, L] + y_seat + y_top + ([yt_toe + 1.0] if weld_top else []))
    # A welded top toe is the edge of the fine zone: the row above must be fine too (no coarse SUBDIVIDE SURFACE).
    x_face, fixed = support_face(m, q, sup, ycs, [ys_toe, yt_toe + (1.0 if weld_top else 0.0)],
                                 [(z_seat, (ys_toe, ys_h)), (z_top, (yt_h, yt_toe))], fine, coarse, L, beam_bf=bf)

    wl = Welds(m, fine, GROUPS["weld_strip"])
    if weld_seat:
        for z, side in ((-c_s / 2, "left"), (c_s / 2, "right")):
            wl.strip("seat_vertical_edge_" + side, [(xs_h, y, z) for y in y_seat], [(x_face, y, z) for y in y_seat])
    if weld_top:
        wl.strip("top_angle_toe", [(xt_h, yt_toe, z) for z in z_top], [(x_face, yt_toe, z) for z in z_top])

    # Seat and top angle legs (mapped: they carry contact springs).
    for y0, y1 in cells(y_seat):
        for z0, z1 in cells(z_seat):
            m.surf([(xs_h, y0, z0), (xs_h, y1, z0), (xs_h, y1, z1), (xs_h, y0, z1)], GROUPS["seat_v"], fine, mapped=True)
    for x0, x1 in cells(x_seat):
        for z0, z1 in cells(z_seat):
            m.surf([(x0, ys_h, z0), (x1, ys_h, z0), (x1, ys_h, z1), (x0, ys_h, z1)], GROUPS["seat_h"], fine, mapped=True)
    for y0, y1 in cells(y_top):
        for z0, z1 in cells(z_top):
            m.surf([(xt_h, y0, z0), (xt_h, y1, z0), (xt_h, y1, z1), (xt_h, y0, z1)], GROUPS["top_v"], fine, mapped=True)
    for x0, x1 in cells(x_top):
        for z0, z1 in cells(z_top):
            m.surf([(x0, yt_h, z0), (x1, yt_h, z0), (x1, yt_h, z1), (x0, yt_h, z1)], GROUPS["top_h"], fine)

    # Beam: flanges and web on common x stations; bottom flange over the seat = bearing group.
    for x0, x1 in cells(xs_beam):
        for z0, z1 in cells(z_bf):
            brg = x1 <= sh + 1e-6 and abs(z0) <= c_s / 2 + 1e-6 and abs(z1) <= c_s / 2 + 1e-6
            m.surf([(x0, -ybf, z0), (x1, -ybf, z0), (x1, -ybf, z1), (x0, -ybf, z1)],
                   GROUPS["beam_bearing"] if brg else GROUPS["beam_flange"], fine, mapped=brg)
            m.surf([(x0, ybf, z0), (x1, ybf, z0), (x1, ybf, z1), (x0, ybf, z1)], GROUPS["beam_flange"], fine)
        m.surf([(x0, -ybf, 0.0), (x1, -ybf, 0.0), (x1, ybf, 0.0), (x0, ybf, 0.0)], GROUPS["beam_web"], fine)

    tip_web = [m.line((x_tip, -ybf, 0.0), (x_tip, ybf, 0.0))]
    tip_top = [m.line((x_tip, ybf, z0), (x_tip, ybf, z1)) for z0, z1 in cells(z_bf)]
    tip_bot = [m.line((x_tip, -ybf, z0), (x_tip, -ybf, z1)) for z0, z1 in cells(z_bf)]

    bolts = {k: [] for k in ("seat_col", "seat_beam", "top_col", "top_beam")}
    spiders = []
    for y in s_rows:
        for z in (-sa["gage_col"] / 2, sa["gage_col"] / 2):
            a, b = (xs_h + off, y, z), (x_face - off, y, z)
            bolts["seat_col"].append(m.line(a, b))
            spiders += [(m.p(*a), "seat_v", sa["dia"]), (m.p(*b), "col_contact", sa["dia"])]
    for z in (-sa["gage_beam"] / 2, sa["gage_beam"] / 2):
        a, b = (x_sb, ys_h + off, z), (x_sb, -ybf - off, z)
        bolts["seat_beam"].append(m.line(a, b))
        spiders += [(m.p(*a), "seat_h", sa["dia"]), (m.p(*b), "beam_bearing", sa["dia"])]
    for z in (() if weld_top else (-ta["gage_col"] / 2, ta["gage_col"] / 2)):
        a, b = (xt_h + off, y_tb, z), (x_face - off, y_tb, z)
        bolts["top_col"].append(m.line(a, b))
        spiders += [(m.p(*a), "top_v", ta["dia"]), (m.p(*b), "col_contact", ta["dia"])]
    for z in (-ta["gage_beam"] / 2, ta["gage_beam"] / 2):
        a, b = (x_tb, yt_h - off, z), (x_tb, ybf + off, z)
        bolts["top_beam"].append(m.line(a, b))
        spiders += [(m.p(*a), "top_h", ta["dia"]), (m.p(*b), "beam_flange", ta["dia"])]

    m.material_elastic(1)
    for name, t in (("sup_flange", sup["tf"]), ("sup_web", sup["tw"]), ("col_contact", contact_t(q, sup)),
                    ("seat_v", ts), ("seat_h", ts), ("top_v", tt), ("top_h", tt),
                    ("beam_flange", tfb), ("beam_bearing", tfb), ("beam_web", tw)):
        m.shell_group(GROUPS[name], t, ncoincide="DOMAIN" if wl.items and name[:4] in ("seat", "top_") else "ALL")
    if wl.items:
        m.shell_group(GROUPS["weld_strip"], ts, ncoincide="DOMAIN")
    # Horizontal bolts: orientation global Z; vertical bolts: global X.
    for key, dia, orient in (("seat_col", sa["dia"], (0.0, 0.0, 1.0)), ("seat_beam", sa["dia"], (1.0, 0.0, 0.0)),
                             ("top_col", ta["dia"], (0.0, 0.0, 1.0)), ("top_beam", ta["dia"], (1.0, 0.0, 0.0))):
        if bolts[key]:
            m.bolt_beams(GROUPS["bolts_" + key], 1, dia, bolts[key], orient=orient)
    for master, grp, dia in spiders:
        m.spider(master, GROUPS[grp], round(dia / 2.0 + 0.175, 3))

    kc = q["k_contact"]
    # Non-coincident face nodes: springs act along the joining line, elongation positive.
    m.nonlinear_k(1, [(1.0, 1.0e-5 * kc), (0.0, 0.0), (-1.0, -kc)])
    m.propertyset(1, nk=1, area=True)
    for name, grp in ((1, "seat_v"), (2, "top_v"), (3, "col_contact"), (4, "beam_bearing"), (5, "seat_h")):
        m.elfaceset_group(name, GROUPS[grp])
    m.spring_group(GROUPS["contact_col"], 1)
    m.spring_elfacesets(GROUPS["contact_col"], [(1, 1, 1, 3, 1, 1), (2, 2, 1, 3, 1, 1)])
    m.spring_group(GROUPS["bearing"], 1)
    m.spring_elfacesets(GROUPS["bearing"], [(3, 4, 3, 5, 3, 1)])
    if wl.items:
        wl.emit(q["k_weld"], q["k_weld_rot"])
    _LAST["welds"] = wl.names
    m.fix_lines(fixed)

    x_infl = {"beam_end": x_b0, "support": 0.0, "tip": x_tip}[q["basis"]]
    couple = V * (x_tip - x_infl) / (2.0 * ybf) / bf
    loads = [(-V / (2.0 * ybf), tip_web, 13)]
    if couple:
        loads += [(-couple, tip_top, 11), (couple, tip_bot, 11)]
    m.line_loads(loads)
    m.ramp(q["steps"])

    info = {
        "groups": GROUPS, "seat_legs": {"vertical": sv, "outstanding": sh, "t": ts},
        "top_legs": {"vertical": tv, "outstanding": th, "t": tt}, "seat_bolt_rows": s_rows, "welds": wl.info(),
        "expected": {"V_total": V,
                     "seat_col_bolt_uniform": V / len(bolts["seat_col"]) if bolts["seat_col"] else None,
                     "seat_weld_uniform_kip_per_in": V / (2 * (ys_h - ys_toe)) if weld_seat else None},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells; beam end %.2f in from the column face." % x_b0,
            "Compression-only area springs %g kip/in^3: beam bottom flange on the seat, seat and top angle "
            "vertical legs on the column flange." % kc,
            "Bolts: beam elements with washer spiders on each ply; no pretension, no hole clearance.",
        ] + (["Seat vertical leg welded to the column along both vertical edges (no top returns), weld strips + "
              "springs k = %g kip/in per node." % q["k_weld"]] if weld_seat else []) + (
            ["Top angle welded to the column along its top toe."] if weld_top else []) + [
            "Beam stub %.1f in, M = 0 at %s (x = %.2f in); column stub +/- %.1f in fixed." %
            (x_tip, q["basis"], x_infl, L),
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
    for k in ("bolts_seat_col", "bolts_seat_beam", "bolts_top_col", "bolts_top_beam"):
        lines.append("ZONELIST ZONENAME=EG%d VARIABLES=NODAL_FORCE-R NODAL_FORCE-S NODAL_FORCE-T" % g[k])
    lines += ["ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["contact_col"],
              "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["bearing"]]
    for k in ("seat_h", "seat_v", "top_v", "beam_web", "beam_bearing"):
        lines.append("ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g[k])
    return "\n".join(lines + weld_plo_lines(_LAST["welds"]) + ["QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Bolt shear/axial per group (node 1; axial < 0 = tension), contact and bearing totals, peaks."""
    import re
    names = {"EG%d" % GROUPS[k]: k for k in ("bolts_seat_col", "bolts_seat_beam", "bolts_top_col", "bolts_top_beam")}
    out = {k: {"shear": [], "axial": []} for k in names.values()}
    out.update({"contact_col_total": 0.0, "bearing_total": 0.0, "peaks": {}})
    zone, var = None, None
    for s in pls.splitlines():
        m = re.search(r"(?:Listing for|Scanning for maximum in) zone (\w+)", s)
        if m:
            zone = m.group(1)
        m = re.match(r"\s*Variable (\S+):", s)
        if m:
            var = m.group(1)
        m = re.match(r"\s*Local node 1\s+(\S+)\s+(\S+)\s+(\S+)", s)
        if m and zone in names:
            r, sv, t = (float(v) for v in m.groups())
            out[names[zone]]["shear"].append(round((sv * sv + t * t) ** 0.5, 3))
            out[names[zone]]["axial"].append(round(r, 3))
        m = re.match(r"\s*Int point 1\s+(-?\d\.\d+E[+-]\d+)", s)
        if m and float(m.group(1)) < 0:
            if zone == "EG%d" % GROUPS["contact_col"]:
                out["contact_col_total"] += float(m.group(1))
            elif zone == "EG%d" % GROUPS["bearing"]:
                out["bearing_total"] += float(m.group(1))
        m = re.match(r"\s*(-?\d\.\d+E[+-]\d+), time", s)
        if m and var:
            if var.endswith("REACTION_SUM"):
                out[var] = round(float(m.group(1)), 4)
            else:
                out["peaks"].setdefault("%s %s" % (zone, var), float(m.group(1)))
    out["contact_col_total"] = round(out["contact_col_total"], 2)
    out["bearing_total"] = round(out["bearing_total"], 2)
    welds = weld_forces(pls, _LAST["welds"])
    if welds:
        out["welds"] = welds
    return out
