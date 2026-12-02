"""Helpers shared by the families: RCSA value parsing and bolt data."""
import math
import re

UNC_TPI = {0.5: 13, 0.625: 11, 0.75: 10, 0.875: 9, 1.0: 8, 1.125: 7, 1.25: 7, 1.375: 6, 1.5: 6,
           1.75: 5, 2.0: 4.5, 2.25: 4.5, 2.5: 4, 2.75: 4, 3.0: 4}

# AISC 360-16 Table J3.2 nominal shear stress Fnv (ksi); N = threads included, X = excluded.
BOLT_FNV = {"A325N": 54.0, "A325X": 68.0, "A490N": 68.0, "A490X": 84.0,
            "F3125A325N": 54.0, "F3125A325X": 68.0, "F3125A490N": 68.0, "F3125A490X": 84.0}
# AISC 360-16 Table J3.4 minimum edge distance (in) by bolt diameter; 1.25 d above 1 1/4 in.
MIN_EDGE = {0.5: 0.75, 0.625: 0.875, 0.75: 1.0, 0.875: 1.125, 1.0: 1.25, 1.125: 1.5, 1.25: 1.625}
# (Fy, Fu) ksi by normalised grade name; params Fy / Fu override.
STEELS = {"A36": (36.0, 58.0), "A57250": (50.0, 65.0), "A992": (50.0, 65.0), "A52950": (50.0, 65.0),
          "A57242": (42.0, 60.0), "A588": (50.0, 70.0)}
# AISC Manual Part 7 (IC method) bolt load-deformation R = Rult (1 - e^(-10 D))^0.55, D_max = 0.34 in.
BEARING_D = (0.005, 0.01, 0.02, 0.04, 0.07, 0.1, 0.15, 0.2, 0.27, 0.34)

_KIP, _IN = 1.0, 1.0
_UNITS = {"": 1.0, "in": _IN, "ft": 12.0, "mm": 1 / 25.4, "cm": 1 / 2.54, "m": 1 / 0.0254,
          "kip": _KIP, "kips": _KIP, "lb": 1e-3, "kn": 0.224809, "n": 0.224809e-3, "ton": 2.20462,
          "tonf": 2.20462, "kg": 2.20462e-3, "kgf": 2.20462e-3}


def _unit_scale(u):
    """Scale to kip-in of a unit string such as 'kip', 'kip*ft', 'kip/ft', 'kip/in2', 'kN/m', 'ksi'."""
    u = u.strip().lower().replace("-", "*").replace("²", "2").replace("^", "")
    special = {"ksi": 1.0, "psi": 1e-3, "mpa": 0.145038, "kpa": 0.145038e-3, "rad": 1.0, "deg": 1.0, "%": 1.0}
    if u in special:
        return special[u]
    num, _, den = u.partition("/")
    s = 1.0
    for f in num.split("*"):
        if f not in _UNITS:
            raise ValueError("Unknown unit %r" % u)
        s *= _UNITS[f]
    if den:
        p = 1
        if den[-1].isdigit():
            den, p = den[:-1], int(den[-1])
        if den not in _UNITS:
            raise ValueError("Unknown unit %r" % u)
        s /= _UNITS[den] ** p
    return s


def qty(value, unit="in"):
    """'1.5 in' / '2 ft' / '40 kip' / '200 kip*ft' / '30.45 kip/ft' -> float in kip-in units."""
    if isinstance(value, (int, float)):
        return float(value)
    m = re.match(r"\s*(-?[\d.eE+-]+)\s*(.*)$", str(value))
    if not m:
        raise ValueError("Cannot parse quantity %r" % value)
    try:
        return float(m.group(1)) * _unit_scale(m.group(2))
    except ValueError:
        raise ValueError("Unknown unit in %r" % value)


def norm_grade(name):
    return "".join(ch for ch in str(name).upper().replace("GR", "") if ch.isalnum())


def steel(part, default="A992"):
    """(Fy, Fu) of a params part ({"material": "A36", "Fy": .., "Fu": ..})."""
    fy, fu = STEELS.get(norm_grade(part.get("material", default)), STEELS[default])
    return float(part.get("Fy", fy)), float(part.get("Fu", fu))


def bearing_curve(r_neg, r_pos):
    """Nonlinear-K rows (relative displacement, force), ascending; flat with a 1 % rise past D_max."""
    f = lambda d: (1.0 - math.exp(-10.0 * d)) ** 0.55
    tail = f(BEARING_D[-1]) + 0.01
    neg = [(-2.0, -r_neg * tail)] + [(-d, -r_neg * f(d)) for d in reversed(BEARING_D)]
    pos = [(d, r_pos * f(d)) for d in BEARING_D] + [(2.0, r_pos * tail)]
    return neg + [(0.0, 0.0)] + pos


def bearing_rn(lc, t, fu, dia):
    """Nominal bearing / tearout of one bolt on one ply, AISC J3.10 (deformation a consideration)."""
    return min(1.2 * lc * t * fu, 2.4 * dia * t * fu)


def bolt_phi_rn(dia, grade="A325-N"):
    """phi Rn (kip) of one bolt shear plane, AISC J3.6 (phi = 0.75, Fnv by grade, gross area)."""
    return 0.75 * BOLT_FNV.get(norm_grade(grade), 54.0) * math.pi * dia * dia / 4.0


def min_edge(dia):
    return MIN_EDGE.get(round(dia, 3), 1.25 * dia)


def precheck(params):
    """Geometry warnings for every bolt group in params (AISC J3.3 spacing, J3.4 edge distance)."""
    out = []
    for key, b in params.items():
        if not (isinstance(b, dict) and key.startswith("bolts") and b.get("dia")):
            continue
        d = float(b["dia"])
        for k in ("lev", "leh", "leh_gusset", "leh_angle"):
            if k in b and float(b[k]) < min_edge(d) - 1e-6:
                out.append("%s.%s = %g in is below the AISC J3.4 minimum edge distance %g in for d = %g in"
                           % (key, k, float(b[k]), min_edge(d), d))
        for k in ("pitch", "gage", "g"):
            if k in b and float(b[k]) < 8.0 / 3.0 * d - 1e-6:
                out.append("%s.%s = %g in is below the AISC J3.3 minimum spacing 2 2/3 d = %.3f in"
                           % (key, k, float(b[k]), 8.0 / 3.0 * d))
    return out


def bolt_diameter(name):
    """'3/4" A325' -> 0.75; '1-1/2" F1554 Gr36' -> 1.5; '1"' -> 1.0."""
    m = re.match(r"\s*(?:(\d+)-)?(\d+)(?:/(\d+))?\s*\"", name)
    if not m:
        raise ValueError("Cannot read the diameter from %r" % name)
    whole = float(m.group(1) or 0)
    if m.group(3):
        return whole + float(m.group(2)) / float(m.group(3))
    return whole + float(m.group(2))


def tensile_area(d):
    """AISC/ASME tensile stress area (in^2) for UNC threads."""
    tpi = UNC_TPI.get(round(d, 3))
    if tpi is None:
        return 0.7854 * d * d * 0.75
    return 0.7854 * (d - 0.9743 / tpi) ** 2
