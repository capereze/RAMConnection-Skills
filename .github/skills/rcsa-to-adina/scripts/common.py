"""Helpers shared by the families: RCSA value parsing and bolt data."""
import math
import re

UNC_TPI = {0.5: 13, 0.625: 11, 0.75: 10, 0.875: 9, 1.0: 8, 1.125: 7, 1.25: 7, 1.375: 6, 1.5: 6,
           1.75: 5, 2.0: 4.5, 2.25: 4.5, 2.5: 4, 2.75: 4, 3.0: 4}


def qty(value, unit="in"):
    """'1.5 in' / '2 ft' / '40 kip' / '200 kip*ft' -> float in kip-in units."""
    if isinstance(value, (int, float)):
        return float(value)
    m = re.match(r"\s*(-?[\d.eE+-]+)\s*(.*)$", str(value))
    if not m:
        raise ValueError("Cannot parse quantity %r" % value)
    v, u = float(m.group(1)), m.group(2).strip().lower()
    scale = {"": 1.0, "in": 1.0, "ft": 12.0, "mm": 1 / 25.4, "cm": 1 / 2.54, "m": 1 / 0.0254,
             "kip": 1.0, "kips": 1.0, "lb": 1e-3, "kip*in": 1.0, "kip*ft": 12.0, "kip-ft": 12.0,
             "kip-in": 1.0, "ksi": 1.0, "kip/in2": 1.0}
    if u not in scale:
        raise ValueError("Unknown unit %r in %r" % (u, value))
    return v * scale[u]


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
