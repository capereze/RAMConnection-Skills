"""Family: bolted extended moment end plate, beam to column flange (RCSA Bentley.AISC.MEPlateBCF).

Configuration implemented: 4-bolt extended both ways (4E): one bolt row outside and one inside each
beam flange, two bolts per row (gage g). Local frame: x along the beam from the column flange outer
face, y up, z horizontal. Written with the column along global Z.
Verified reference: C:/Dev/adina-work/MEPJ1 (tension bolts inner 37.5 / outer 35.3 kip, prying 27.7 kip).
"""
import math

from aui import AuiModel, cells, unique_sorted
from common import bearing_curve, bearing_rn, bolt_phi_rn, steel, tensile_area
from sections import lookup
from welds import Welds, forces as weld_forces, plo_lines as weld_plo_lines

GROUPS = {"col_flange": 1, "col_contact": 2, "col_web": 3, "plate": 4, "beam_flange": 5,
          "beam_web": 6, "contact": 7, "bolt_axial": 8, "bolt_shear": 9, "bolt_beam": 10, "bolt_ties": 11}

# AISC 360 Table J3.1 minimum bolt pretension Tb (kip) by diameter (in).
TB = {"A325": {0.5: 12, 0.625: 19, 0.75: 28, 0.875: 39, 1.0: 51, 1.125: 56, 1.25: 71, 1.375: 85, 1.5: 103},
      "A490": {0.5: 15, 0.625: 24, 0.75: 35, 0.875: 49, 1.0: 64, 1.125: 80, 1.25: 102, 1.375: 121, 1.5: 148}}

DEFAULTS = {
    "column_half_length": 30.0,
    "mesh_fine": 0.5,
    "mesh_coarse": 1.0,
    "k_contact": 10000.0,     # kip/in^3 per area, compression only
    "k_bolt_shear": 1000.0,   # kip/in per bolt and direction
    "steps": 10,
    "pretension": False,      # True: bolts start at Tb (AISC Table J3.1; bolts.Tb overrides)
    "bolt_model": "rigid",    # "rigid" (linear shear springs) or "bearing" (AISC bearing/tearout curve in V)
    "k_tie": 1.0e6,           # bearing model: rotational ties bolt end -> washer spider
    "weld_model": "rigid",    # "rigid" (shared nodes) or "springs" (beam-to-plate weld force per inch)
    "k_weld": 1.0e5,          # kip/in per weld node and direction
    "k_weld_rot": 1.0e5,      # kip-in/rad per weld node (fillets both sides: rotations tied)
}

_LAST = {"welds": []}         # weld names of the last build (read by plo; validate.py restores them for summarize)


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    # support "splice" (MEPlateBeamSplice): symmetric half model, the mirror plate is a rigid plane x = 0 reached
    # through grounded contact springs and half-length bolts (the joint is symmetric about the faying surface).
    splice = q.get("support") == "splice"
    bm = lookup(q["beam"]["section"], sections_dir)
    cl = bm if splice else lookup(q["column"]["section"], sections_dir)
    pl, bo, ld = q["plate"], q["bolts"], q["load"]
    tp, dia, g = pl["t"], bo["dia"], bo["g"]
    pfo, pfi, lev, leh = bo["pfo"], bo["pfi"], bo["lev"], bo["leh"]
    V, M = float(ld["V"]), float(ld["M"])          # V up (kip); M at the column face (kip-in), + = bottom flange in tension

    tfc = cl["tf"]
    xcf1, xcf2 = -tfc / 2.0, -(cl["d"] - tfc / 2.0)
    zc, yc = cl["bf"] / 2.0, q["column_half_length"]
    db, tfb, twb = bm["d"], bm["tf"], bm["tw"]
    ybf, zbf = db / 2.0 - tfb / 2.0, bm["bf"] / 2.0
    xp = tp / 2.0
    zp = pl.get("width", g + 2 * leh) / 2.0
    yp = db / 2.0 + pl.get("ext", pfo + lev)
    zbolt = g / 2.0
    y_out, y_in = db / 2.0 + pfo, db / 2.0 - tfb - pfi
    if splice:
        zc = zp + 1.0
    if not (zbolt < zp < zc):
        raise ValueError("Plate width must exceed the gage and be narrower than the column flange")

    # Stub length: V * L reproduces M when reasonable; otherwise a 2d stub plus a flange couple at the tip.
    L = M / V if V > 0 and 1.5 * db <= M / V <= 120.0 else 2.0 * db
    couple = (M - V * L) / (2.0 * ybf)

    weld_springs = q["weld_model"] == "springs"
    m = AuiModel("RCSA MEP 4E %s to %s V=%g M=%g" % (q["beam"]["section"], "splice" if splice else q["column"]["section"],
                                                    V, M / 12.0),
                 default_mesh=q["mesh_fine"] if weld_springs else q["mesh_coarse"])
    fine = q["mesh_fine"]
    zg = unique_sorted([-zp, -zbf, -zbolt, 0.0, zbolt, zbf, zp])
    zg = [z for z in zg if -zp <= z <= zp]
    yg = unique_sorted([-yp, -y_out, -ybf, -y_in, y_in, ybf, y_out, yp])
    zcs = unique_sorted([-zc, zc] + zg)
    ycs = unique_sorted([-yc, yc] + yg)
    zfl = unique_sorted([-zbf, -zbolt, 0.0, zbolt, zbf] + [z for z in (-zp, zp) if -zbf < z < zbf])
    yweb = unique_sorted([-ybf, -y_in, y_in, ybf])

    fixed = []
    for yy in (() if splice else (-yc, yc)):
        fixed += [m.line((xcf1, yy, za), (xcf1, yy, zb)) for za, zb in cells(zcs)]
        fixed += [m.line((xcf2, yy, za), (xcf2, yy, zb)) for za, zb in ((-zc, 0.0), (0.0, zc))]
        fixed.append(m.line((xcf2, yy, 0.0), (xcf1, yy, 0.0)))
    tip_web = [m.line((L, ya, 0.0), (L, yb, 0.0)) for ya, yb in cells(yweb)]
    tip_top = [m.line((L, ybf, za), (L, ybf, zb)) for za, zb in cells(zfl)]
    tip_bot = [m.line((L, -ybf, za), (L, -ybf, zb)) for za, zb in cells(zfl)]

    # Column near flange: contact zone (mapped, same grid as the plate) and the rest.
    for ya, yb in cells(ycs) if not splice else []:
        for za, zb in cells(zcs):
            inside = -yp <= ya and yb <= yp and -zp <= za and zb <= zp
            m.surf([(xcf1, ya, za), (xcf1, yb, za), (xcf1, yb, zb), (xcf1, ya, zb)],
                   GROUPS["col_contact"] if inside else GROUPS["col_flange"],
                   fine if inside else None, mapped=inside)
    for ya, yb in cells(ycs) if not splice else []:
        conn = -yp <= ya and yb <= yp
        for za, zb in ((-zc, 0.0), (0.0, zc)):
            m.surf([(xcf2, ya, za), (xcf2, yb, za), (xcf2, yb, zb), (xcf2, ya, zb)], GROUPS["col_flange"])
        m.surf([(xcf2, ya, 0.0), (xcf1, ya, 0.0), (xcf1, yb, 0.0), (xcf2, yb, 0.0)], GROUPS["col_web"],
               fine if conn else None, mapped=conn)

    for ya, yb in cells(yg):
        for za, zb in cells(zg):
            m.surf([(xp, ya, za), (xp, yb, za), (xp, yb, zb), (xp, ya, zb)], GROUPS["plate"], fine, mapped=True)
    # Weld springs: the beam end gets its own nodes (tag 1) on the plate; springs join them to the plate lines.
    wl = Welds(m, fine, None)
    wt = 1 if weld_springs else 0
    if weld_springs:
        wl.direct("top_flange", [(xp, ybf, z) for z in zfl])
        wl.direct("bottom_flange", [(xp, -ybf, z) for z in zfl])
        wl.direct("web", [(xp, y, 0.0) for y in yweb])
    for yf in (ybf, -ybf):
        for za, zb in cells(zfl):
            m.surf([(xp, yf, za, wt), (L, yf, za, 0), (L, yf, zb, 0), (xp, yf, zb, wt)], GROUPS["beam_flange"], fine,
                   mapped=True)
    for ya, yb in cells(yweb):
        m.surf([(xp, ya, 0.0, wt), (L, ya, 0.0, 0), (L, yb, 0.0, 0), (xp, yb, 0.0, wt)], GROUPS["beam_web"], fine,
               mapped=True)

    bolts = [(m.p(xp, yy, zz), 0 if splice else m.p(xcf1, yy, zz))
             for yy in (y_out, y_in, -y_in, -y_out) for zz in (zbolt, -zbolt)]
    bearing = q["bolt_model"] == "bearing"
    if q["bolt_model"] not in ("rigid", "bearing"):
        raise ValueError("bolt_model must be rigid or bearing")
    if bearing and splice:
        raise ValueError("bolt_model bearing is implemented for the beam-to-column-flange end plate only")
    off = 0.05
    if bearing:
        # Bolt = beam from the plate node to a point just off the column flange; that end is joined by springs
        # to a coincident (separate) washer-spider master on the flange, so each spring acts along its DOF.
        blines, pairs = [], []
        for yy in (y_out, y_in, -y_in, -y_out):
            for zz in (zbolt, -zbolt):
                e = (xcf1 + off, yy, zz)
                blines.append(m.line((xp, yy, zz), e))
                pairs.append((m.p(*e, tag=2), m.p(*e)))      # (flange side, bolt end): elongation positive

    m.material_elastic(1)
    for name, t in ((("col_flange", tfc), ("col_contact", tfc), ("col_web", cl["tw"])) if not splice else ()) + \
            (("plate", tp), ("beam_flange", tfb), ("beam_web", twb)):
        m.shell_group(GROUPS[name], t, ncoincide="DOMAIN" if weld_springs and name.startswith("beam") else "ALL")

    kc = q["k_contact"]
    # Splice: half bolt (grip 2 tp, half length tp) to the symmetry plane.
    k_bolt = 29000.0 * tensile_area(dia) / (tp if splice else tp + tfc)
    k_ax = k_bolt
    if bearing:
        # Axial spring in series with the bolt beam (gross area) gives k_bolt overall.
        k_beam = 29000.0 * math.pi * dia * dia / 4.0 / (xp - xcf1 - off)
        k_ax = 1.0 / (1.0 / k_bolt - 1.0 / k_beam)
    # Non-coincident plate->flange nodes: springs act along the joining line, elongation positive.
    m.nonlinear_k(1, [(1.0, 1.0e-5 * kc), (0.0, 0.0), (-1.0, -kc)])
    if q["pretension"]:
        # Pre-stretched bolt: force Tb at zero relative displacement, slack below -Tb / k.
        tb = float(bo.get("Tb", TB["A490" if "490" in str(bo.get("grade", "")) else "A325"].get(round(dia, 3), 0.0)))
        if tb <= 0:
            raise ValueError("pretension: no Table J3.1 value for d = %g in; give bolts.Tb" % dia)
        d0 = tb / k_ax
        m.nonlinear_k(2, [(-1.0, -1.0e-3 * k_ax * (1.0 - d0)), (-d0, 0.0), (1.0, k_ax * (1.0 + d0))])
    else:
        tb = 0.0
        m.nonlinear_k(2, [(1.0, k_ax), (0.0, 0.0), (-1.0, -1.0e-3 * k_ax)])
    m.propertyset(1, nk=1, area=True)
    m.propertyset(2, nk=2)
    m.propertyset(3, k=q["k_bolt_shear"])
    caps = []
    if bearing:
        # Vertical shear: Rult = nominal min(bolt shear, plate and column flange bearing/tearout), the smaller
        # of the up and down tearout (symmetric curve); horizontal shear stays linear.
        dh = dia + 1.0 / 16.0
        rnv = bolt_phi_rn(dia, bo.get("grade", "A325-N")) / 0.75
        fu_p = steel(pl, "A36")[1]
        fu_c = steel(q["column"], "A992")[1]
        # Plate tearout: outer row to the plate edge or the inner row, inner row to the outer row or across the web.
        lc_pl = {y_out: min(yp - y_out - dh / 2.0, y_out - y_in - dh), y_in: min(y_out - y_in - dh, 2 * y_in - dh)}
        for k, (yy, zz) in enumerate((yy, zz) for yy in (y_out, y_in, -y_in, -y_out) for zz in (zbolt, -zbolt)):
            lc = lc_pl[abs(yy)]
            r = min(rnv, bearing_rn(lc, tp, fu_p, dia), bearing_rn(1e9, tfc, fu_c, dia))
            caps.append(round(r, 2))
            m.nonlinear_k(10 + k, bearing_curve(r, r))
            m.propertyset(10 + k, nk=10 + k)
        m.propertyset(9, k=q["k_tie"])
        m.bolt_beams(GROUPS["bolt_beam"], 1, dia, blines, orient=(0.0, 0.0, 1.0))
        m.gpoints([f for f, _ in pairs])
        for f, _ in pairs:
            m.spider(f, GROUPS["col_contact"], round(dia / 2.0 + 0.175, 3))
        bolts = pairs
    m.spring_group(GROUPS["contact"], 1)
    m.elfaceset_group(1, GROUPS["plate"])
    if splice:
        # Grounded: relative displacement = plate x-displacement (towards the mirror plate = compression).
        m.spring_elfacesets(GROUPS["contact"], [(1, 1, 1, 0, None, 1)])
    else:
        m.elfaceset_group(2, GROUPS["col_contact"])
        m.spring_elfacesets(GROUPS["contact"], [(1, 1, 1, 2, 1, 1)])
    m.spring_group(GROUPS["bolt_axial"], 2)
    m.spring_points(GROUPS["bolt_axial"], [(i, a, 1, b, 1, 2) for i, (a, b) in enumerate(bolts, start=1)])
    m.spring_group(GROUPS["bolt_shear"], 3)
    rows, n = [], 0
    for k, (a, b) in enumerate(bolts):
        for d in (2, 3):
            n += 1
            rows.append((n, a, d, b, d, 10 + k if bearing and d == 3 else 3))
    m.spring_points(GROUPS["bolt_shear"], rows)
    if bearing:
        m.spring_group(GROUPS["bolt_ties"], 9)
        m.spring_points(GROUPS["bolt_ties"], [(3 * k + j + 1, a, d, b, d, 9) for k, (a, b) in enumerate(bolts)
                                              for j, d in enumerate((4, 5, 6))])
    if wl.items:
        wl.emit(q["k_weld"], q["k_weld_rot"])
    _LAST["welds"] = wl.names
    if fixed:
        m.fix_lines(fixed)

    loads = [(V / (2.0 * ybf), tip_web, 13)]
    if abs(couple) > 1e-9:
        f = couple / (2.0 * zbf)
        loads += [(-f, tip_top, 11), (f, tip_bot, 11)]
    m.line_loads(loads)
    m.ramp(q["steps"])

    h0, h1 = db - tfb / 2.0 + pfo, db - 1.5 * tfb - pfi    # bolt rows to the compression flange centre
    info = {
        "groups": GROUPS, "stub_length": L, "tip_couple_force": couple, "k_bolt": k_bolt,
        "bolt_rows_y": [y_out, y_in, -y_in, -y_out], "plate": {"width": 2 * zp, "height": 2 * yp},
        "welds": wl.info(), "options": {"pretension": tb, "weld_model": q["weld_model"],
                                       "bolt_model": q["bolt_model"], "bearing_rult": caps},
        "expected": {"V_total": V, "M_face": M, "bolt_tension_no_prying": M / (2.0 * (h0 + h1)),
                     "flange_force": M / (db - tfb)},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells; plate %.2f x %.2f in (width x height)%s."
            % (2 * zp, 2 * yp, "" if "width" in pl else " from g + 2 Leh and pfo + Lev"),
            ("Plate-to-plate contact (symmetric half model, rigid mirror plane at the faying surface): "
             "compression-only grounded area springs %g kip/in^3." % kc) if splice else
            "Plate-to-column contact: compression-only area springs %g kip/in^3." % kc,
            "Bolts: tension-only axial springs k = E At / %s = %.0f kip/in, shear springs %s; %s."
            % ("tp (half bolt)" if splice else "(tp + tfc)", k_bolt,
               ("vertical: AISC bearing curve R = Rult (1 - e^(-10 D))^0.55, Rult = nominal min(bolt shear, plate and "
                "flange bearing/tearout) = %s kip, horizontal %g kip/in" % (sorted(set(caps)), q["k_bolt_shear"]))
               if bearing else "%g kip/in" % q["k_bolt_shear"],
               "pretension Tb = %g kip (AISC Table J3.1) at zero load" % tb if tb else "no pretension"),
            "Beam stub %.1f in%s%s." %
            (L, "" if abs(couple) < 1e-9 else " + tip flange couple",
             "" if splice else "; column stub +/- %.1f in fixed" % yc),
            ("Beam-to-plate welds = springs k = %g kip/in per node and direction (flanges and web), rotations tied; "
             "no column stiffeners." % q["k_weld"]) if weld_springs else
            "Welds = shared nodes; no column stiffeners.",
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
        "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["bolt_axial"],
        "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["bolt_shear"],
        "ZONELIST ZONENAME=EG%d VARIABLES=ELASTIC_FORCE" % g["contact"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["plate"],
        "ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g["col_contact"],
    ] + weld_plo_lines(_LAST["welds"]) + [
        "QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Bolt axial forces (order: outer top, inner top, inner bottom, outer bottom; 2 per row) and contact."""
    import re
    out = {"bolt_tension": [], "contact_compression_total": 0.0, "peaks": {}}
    shear = []
    zone, var = None, None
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
        if mm and var:
            if var.endswith("REACTION_SUM"):
                out[var] = round(float(mm.group(1)), 3)
            else:
                out["peaks"].setdefault("%s %s" % (zone, var), float(mm.group(1)))
    out["contact_compression_total"] = round(out["contact_compression_total"], 2)
    out["bolt_tension_sum"] = round(sum(out["bolt_tension"]), 2)
    if shear:
        # Springs per bolt: horizontal (global Y) then vertical (global Z), same bolt order as bolt_tension.
        out["bolt_shear_vertical"] = [round(v, 2) for v in shear[1::2]]
        out["bolt_shear_horizontal"] = [round(v, 2) for v in shear[0::2]]
        out["bolt_shear_vertical_sum"] = round(sum(shear[1::2]), 2)
    welds = weld_forces(pls, _LAST["welds"])
    if welds:
        out["welds"] = welds
    return out
