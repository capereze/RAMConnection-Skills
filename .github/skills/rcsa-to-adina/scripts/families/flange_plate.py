"""Family: bolted flange-plated moment connection, beam to column flange (RCSA Bentley.AISC.FPlatesBCF).

Top plate on the top flange and bottom plate under the bottom flange, each bolted to the beam flange
(nr rows x 2 bolts) and welded to the column flange (plate edge on the flange mid-surface). FPlatesBCF
carries the moment and axial force only (the shear connection is a separate RCSA connection), so the beam
web is not connected and the stub is loaded by a pure couple. Local frame: x along the beam from the column
flange face, y up, z across. Written with y along global Z.
"""
from aui import AuiModel, cells, unique_sorted
from sections import lookup
from supports import _support_column_flange
from welds import Welds, forces as weld_forces, plo_lines as weld_plo_lines

GROUPS = {"sup_flange": 1, "sup_web": 2, "plate_top": 4, "plate_bot": 5, "beam_flange": 6, "beam_web": 7,
          "bolts_top": 8, "bolts_bot": 9}

DEFAULTS = {
    "setback": 0.5,
    "stub_length": 36.0,
    "support_half_length": 36.0,
    "mesh_fine": 0.5,
    "mesh_coarse": 1.0,
    "bolt_offset": 0.05,
    "weld_model": "rigid",    # "rigid" (shared nodes) or "springs" (plate-to-column weld force per inch)
    "k_weld": 1.0e5,          # kip/in per weld node and direction
    "k_weld_rot": 1.0e5,      # kip-in/rad per weld node
}

_LAST = {"welds": []}         # weld names of the last build (read by plo; validate.py restores them for summarize)


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    bm, sup = lookup(q["beam"]["section"], sections_dir), lookup(q["column"]["section"], sections_dir)
    pt, pb, bo = q["plate_top"], q["plate_bot"], q["bolts"]
    M, P = float(q["load"]["M"]), float(q["load"].get("P", 0.0))
    off, fine, coarse, L = q["bolt_offset"], q["mesh_fine"], q["mesh_coarse"], q["support_half_length"]

    d, bf, tw, tfb = bm["d"], bm["bf"], bm["tw"], bm["tf"]
    ybf = (d - tfb) / 2.0
    x_b0, x_tip = (q["setback"] if q["setback"] >= 0.25 else 0.5), q["stub_length"]
    n, s, g, dia = int(bo["n"]), bo["pitch"], bo["gage"], bo["dia"]
    if max(pt["width"], pb["width"]) > sup["bf"]:
        raise ValueError("Flange plate wider than the column flange")

    weld_springs = q["weld_model"] == "springs"
    m = AuiModel("RCSA FP BCF %s to %s M=%g kip-in" % (q["beam"]["section"], q["column"]["section"], M),
                 default_mesh=fine if weld_springs else coarse)
    plates = []
    for key, pl, sgn in (("top", pt, 1.0), ("bot", pb, -1.0)):
        yp = sgn * (d / 2.0 + pl["t"] / 2.0)
        rows = [pl["length"] - pl["lev"] - i * s for i in range(n)]
        if min(rows) - x_b0 < 0.75:
            raise ValueError("Bolt rows of the %s plate too close to the beam end" % key)
        plates.append((key, pl, sgn, yp, rows))

    zbf = [-bf / 2.0, bf / 2.0]
    zall = unique_sorted([0.0, -g / 2.0, g / 2.0] + zbf + [v * pl["width"] / 2.0 for pl in (pt, pb) for v in (-1, 1)])
    zfl = [z for z in zall if abs(z) <= bf / 2.0 + 1e-6]
    xs_beam = unique_sorted([x_b0, x_tip] + [r for _, _, _, _, rows in plates for r in rows]
                            + [pt["length"], pb["length"]])
    ys_pl = [plates[1][3], plates[0][3]]
    # Weld springs: the weld lines (plate ends) must not be on the edge of the fine zone (coarse NDIV override).
    y_fine = [ys_pl[0] - 1.0, ys_pl[1] + 1.0] if weld_springs else ys_pl
    ycs = unique_sorted([-L, L] + ys_pl + (y_fine if weld_springs else []))
    x_face, fixed = _support_column_flange(m, sup, ycs, y_fine, [], fine, coarse, L, zextra=zall)

    wl = Welds(m, fine, None)
    wt = 1 if weld_springs else 0
    bolts = {"top": [], "bot": []}
    spiders = []
    for key, pl, sgn, yp, rows in plates:
        zp = [z for z in zall if abs(z) <= pl["width"] / 2.0 + 1e-6]
        if weld_springs:
            d16 = (q.get("weld_sixteenths") or {}).get(key)
            # Fillets above and below the plate: total throat 2 x 0.707 w.
            wl.direct("plate_%s_to_column" % key, [(x_face, yp, z) for z in zp], 2 * 0.7071 * d16 / 16.0 if d16 else None)
        xp = unique_sorted([x_face] + [x for x in xs_beam if x <= pl["length"] + 1e-6])
        for x0, x1 in cells(xp):
            t0 = wt if x0 == x_face else 0
            for z0, z1 in cells(zp):
                m.surf([(x0, yp, z0, t0), (x1, yp, z0, 0), (x1, yp, z1, 0), (x0, yp, z1, t0)], GROUPS["plate_" + key],
                       fine)
        yf = sgn * ybf
        for x in rows:
            for z in (-g / 2.0, g / 2.0):
                a, b = (x, yp - sgn * off, z), (x, yf + sgn * off, z)
                bolts[key].append(m.line(a, b))
                spiders += [(m.p(*a), GROUPS["plate_" + key]), (m.p(*b), GROUPS["beam_flange"])]

    for x0, x1 in cells(xs_beam):
        for yf in (-ybf, ybf):
            for z0, z1 in cells(zfl):
                m.surf([(x0, yf, z0), (x1, yf, z0), (x1, yf, z1), (x0, yf, z1)], GROUPS["beam_flange"], fine)
        m.surf([(x0, -ybf, 0.0), (x1, -ybf, 0.0), (x1, ybf, 0.0), (x0, ybf, 0.0)], GROUPS["beam_web"], fine)
    tip_top = [m.line((x_tip, ybf, z0), (x_tip, ybf, z1)) for z0, z1 in cells(zfl)]
    tip_bot = [m.line((x_tip, -ybf, z0), (x_tip, -ybf, z1)) for z0, z1 in cells(zfl)]

    m.material_elastic(1)
    for name, t in (("sup_flange", sup["tf"]), ("sup_web", sup["tw"]), ("plate_top", pt["t"]),
                    ("plate_bot", pb["t"]), ("beam_flange", tfb), ("beam_web", tw)):
        m.shell_group(GROUPS[name], t, ncoincide="DOMAIN" if weld_springs and name.startswith("plate") else "ALL")
    for key in ("top", "bot"):
        m.bolt_beams(GROUPS["bolts_" + key], 1, dia, bolts[key], orient=(1.0, 0.0, 0.0))
    for master, grp in spiders:
        m.spider(master, grp, round(dia / 2.0 + 0.175, 3))
    if wl.items:
        wl.emit(q["k_weld"], q["k_weld_rot"])
    _LAST["welds"] = wl.names
    m.fix_lines(fixed)

    # M < 0 (hogging) puts the top flange in tension: tip forces +x on top, -x on bottom; P by flange area.
    f = -M / (2.0 * ybf) / bf
    fa = P / 2.0 / bf
    m.line_loads([(f + fa, tip_top, 11), (-f + fa, tip_bot, 11)])

    info = {
        "groups": GROUPS, "bolt_rows_x": plates[0][4], "welds": wl.info(),
        "expected": {"M": M, "flange_force_M_over_d": abs(M) / d, "plate_force_M_over_d_plus_tp": abs(M) / (d + pt["t"]),
                     "bolt_shear_uniform": abs(M) / d / (2 * n)},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells; no contact between plates and flanges.",
            ("Plate-to-column welds = springs k = %g kip/in per node and direction, rotations tied." % q["k_weld"])
            if weld_springs else
            "Plate-to-column welds = shared nodes along the plate end on the column flange mid-surface.",
            "Bolts: beam elements with washer spiders; no pretension, no hole clearance.",
            "Beam web not connected (shear connection is separate in RCSA); stub %.1f in under a pure couple "
            "M = %g kip-in%s; column stub +/- %.1f in fixed, no stiffeners." % (x_tip, M, "" if not P else
                                                                                 ", P = %g kip" % P, L),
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
    for k in ("plate_top", "plate_bot", "sup_flange", "sup_web", "beam_flange"):
        lines.append("ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g[k])
    return "\n".join(lines + weld_plo_lines(_LAST["welds"]) + ["QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Bolt shears per plate (node 1, row nearest the beam tip first) and their sums; peaks."""
    import re
    names = {"EG%d" % GROUPS["bolts_top"]: "bolts_top", "EG%d" % GROUPS["bolts_bot"]: "bolts_bot"}
    out = {"bolts_top": [], "bolts_bot": [], "peaks": {}}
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
            _, sv, t = (float(v) for v in m.groups())
            out[names[zone]].append(round((sv * sv + t * t) ** 0.5, 3))
        m = re.match(r"\s*(-?\d\.\d+E[+-]\d+), time", s)
        if m and var:
            if var.endswith("REACTION_SUM"):
                out[var] = round(float(m.group(1)), 4)
            else:
                out["peaks"].setdefault("%s %s" % (zone, var), float(m.group(1)))
    for k in ("bolts_top", "bolts_bot"):
        out[k + "_sum"] = round(sum(out[k]), 2)
    welds = weld_forces(pls, _LAST["welds"])
    if welds:
        out["welds"] = welds
    return out
