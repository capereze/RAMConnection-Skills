"""Family: directly welded moment connection, beam to column flange (RCSA Bentley.AISC.DWeldedBCF).

Beam flanges (CJP) and web welded directly to the column flange: shared nodes along the beam end on the
column flange mid-surface. Checks are on the column (flange local bending, web local yielding/crippling,
panel zone). Local frame: x along the beam from the column flange face, y up, z across. Written with y
along global Z.
"""
from aui import AuiModel, cells, unique_sorted
from sections import lookup
from supports import _support_column_flange

GROUPS = {"sup_flange": 1, "sup_web": 2, "beam_flange": 6, "beam_web": 7}

DEFAULTS = {
    "stub_length": 36.0,
    "support_half_length": 36.0,
    "mesh_fine": 0.5,
    "mesh_coarse": 1.0,
}


def build(p, sections_dir=None):
    q = dict(DEFAULTS, **p)
    bm, sup = lookup(q["beam"]["section"], sections_dir), lookup(q["column"]["section"], sections_dir)
    V, M, P = float(q["load"].get("V", 0.0)), float(q["load"]["M"]), float(q["load"].get("P", 0.0))
    fine, coarse, L = q["mesh_fine"], q["mesh_coarse"], q["support_half_length"]

    d, bf, tw, tfb = bm["d"], bm["bf"], bm["tw"], bm["tf"]
    ybf = (d - tfb) / 2.0
    if bf > sup["bf"]:
        raise ValueError("Beam flange wider than the column flange")
    x_tip = q["stub_length"]

    m = AuiModel("RCSA DW BCF %s to %s M=%g V=%g" % (q["beam"]["section"], q["column"]["section"], M, V),
                 default_mesh=coarse)
    zfl = [-bf / 2.0, 0.0, bf / 2.0]
    x_face, fixed = _support_column_flange(m, sup, unique_sorted([-L, L, -ybf, ybf]), [-ybf, ybf], [], fine,
                                           coarse, L, zextra=zfl)
    for yf in (-ybf, ybf):
        for z0, z1 in cells(zfl):
            m.surf([(x_face, yf, z0), (x_tip, yf, z0), (x_tip, yf, z1), (x_face, yf, z1)], GROUPS["beam_flange"], fine)
    m.surf([(x_face, -ybf, 0.0), (x_tip, -ybf, 0.0), (x_tip, ybf, 0.0), (x_face, ybf, 0.0)], GROUPS["beam_web"], fine)
    tip_web = [m.line((x_tip, -ybf, 0.0), (x_tip, ybf, 0.0))]
    tip_top = [m.line((x_tip, ybf, z0), (x_tip, ybf, z1)) for z0, z1 in cells(zfl)]
    tip_bot = [m.line((x_tip, -ybf, z0), (x_tip, -ybf, z1)) for z0, z1 in cells(zfl)]

    m.material_elastic(1)
    for name, t in (("sup_flange", sup["tf"]), ("sup_web", sup["tw"]), ("beam_flange", tfb), ("beam_web", tw)):
        m.shell_group(GROUPS[name], t)
    m.fix_lines(fixed)

    # Downward V at the tip gives hogging V * (x_tip - x_face) at the face; a tip couple makes up M.
    m_add = M + V * (x_tip - x_face)
    f = -m_add / (2.0 * ybf) / bf          # +x on the top flange for a hogging (negative) couple
    fa = P / 2.0 / bf
    loads = [(f + fa, tip_top, 11), (-f + fa, tip_bot, 11)]
    if V:
        loads.insert(0, (-V / (2.0 * ybf), tip_web, 13))
    m.line_loads(loads)

    pf = abs(M) / (d - tfb)
    info = {
        "groups": GROUPS, "tip_couple": m_add,
        "expected": {"V_total": V, "M_face": M, "flange_force_Pf": pf,
                     "panel_zone_shear_stress": pf / ((sup["d"] - sup["tf"]) * sup["tw"])},
        "assumptions": [
            "Linear elastic steel; 6-DOF mid-surface shells; welds (CJP flanges, web) = shared nodes on the "
            "column flange mid-surface.",
            "Beam stub %.1f in with tip shear %g kip and tip couple %.1f kip-in (M = %g kip-in at the face)."
            % (x_tip, V, m_add, M),
            "Column stub +/- %.1f in fixed; no stiffeners or doublers; no column axial load." % L,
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
    for k in ("sup_flange", "sup_web", "beam_flange", "beam_web"):
        lines.append("ZONEMAX ZONENAME=EG%d TYPE=MAXIMUM NUMBER=1 VARIABLES=EFFECTIVE_STRESS" % g[k])
    return "\n".join(lines + ["QUIT IMMEDIATE=YES", ""])


def summarize(pls):
    """Reactions and effective-stress peaks per group."""
    import re
    out = {"peaks": {}}
    zone, var = None, None
    for s in pls.splitlines():
        m = re.search(r"(?:Listing for|Scanning for maximum in) zone (\w+)", s)
        if m:
            zone = m.group(1)
        m = re.match(r"\s*Variable (\S+):", s)
        if m:
            var = m.group(1)
        m = re.match(r"\s*(-?\d\.\d+E[+-]\d+), time", s)
        if m and var:
            if var.endswith("REACTION_SUM"):
                out[var] = round(float(m.group(1)), 4)
            else:
                out["peaks"].setdefault("%s %s" % (zone, var), float(m.group(1)))
    return out
