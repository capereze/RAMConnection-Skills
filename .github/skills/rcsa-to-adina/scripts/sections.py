"""Section dimensions from the RAM Connection section database (*.sec, tab-separated).

RCSA names sections like "W 18X35", "L 4X4X3_8", "HSS_SQR 6X6X3_8", "HSS_RECT 8X4X1_4", "HSS_RND 6.625X0.280";
AISC-style names ("L 4X4X3/8", "HSS 6X6X3/8") are accepted too. Returns the row as a dict of floats.
The database folder is found automatically or given with --sections-dir / RCSA_SECTIONS_DIR.
Dimensions registered with register() (params JSON "sections" table) take precedence, so a build needs no
RCSA install: W/WT {d, bf, tw, tf}, L/LU {a, b, t}, HSS_SQR/HSS_RECT {a (height), b, t (design wall)},
HSS_RND {D, t (design wall)}.
"""
import glob
import os

_REGISTERED = {}


def rcsa_name(name):
    """AISC-style name -> RCSA database name ('HSS 6X6X3/8' -> 'HSS_SQR 6X6X3_8')."""
    name = " ".join(name.split()).replace("/", "_")
    head, _, dims = name.partition(" ")
    if head.upper() == "HSS" and dims:
        p = dims.upper().split("X")
        head = "HSS_RND" if len(p) == 2 else "HSS_SQR" if p[0] == p[1] else "HSS_RECT"
    return (head.upper() + " " + dims).strip()


def _key(name):
    return rcsa_name(name).replace(" ", "").upper()


def register(table):
    """table: {section name: {dimension: value}}; replaces any earlier registration."""
    _REGISTERED.clear()
    for name, dims in (table or {}).items():
        _REGISTERED[_key(name)] = dict({k: float(v) for k, v in dims.items()}, _file="params")
        check(name, _REGISTERED[_key(name)])


def _frac(s):
    s = s.replace("_", "/")      # RCSA writes 3/8 as 3_8
    whole, _, f = s.partition("-") if "/" in s.partition("-")[2] else ("0", "", s)
    n, _, dd = f.partition("/")
    return float(whole) + (float(n) / float(dd) if dd else float(n))


def check(name, r, tol=0.10):
    """Catch typos in hand-entered dimensions: W/WT area against the nominal weight (A ~ w / 3.4),
    L and HSS dimensions against the name. Raises ValueError naming the suspect section."""
    key = _key(name)
    try:
        if key.startswith(("W", "WT")) and "X" in key and not key.startswith("WX"):
            w = float(key.split("X")[1])
            d, bf, tw, tf = r["d"], r["bf"], r["tw"], r["tf"]
            a = 2 * bf * tf + (d - 2 * tf) * tw if not key.startswith("WT") else bf * tf + (d - tf) * tw
            if abs(a - w / 3.4) > tol * w / 3.4:
                raise ValueError("%s: area from d, bf, tw, tf = %.2f in2 but the nominal weight %g lb/ft gives "
                                 "%.2f in2; check the dimensions" % (name, a, w, w / 3.4))
        elif key.startswith(("L", "HSS")):
            parts = name.split()[-1].upper().split("X")
            dims = [_frac(p) for p in parts]
            got = [r["a"], r["b"]] if len(dims) == 3 else []
            for nominal, v in zip(dims[:2], got):
                if abs(v - nominal) > 0.01 + 0.02 * nominal:
                    raise ValueError("%s: a, b = %g, %g do not match the name" % (name, r["a"], r["b"]))
            if len(dims) == 3 and not 0.9 * dims[2] <= r["t"] <= dims[2] * 1.01:
                raise ValueError("%s: t = %g does not match the nominal %g (HSS design wall 0.93 t)"
                                 % (name, r["t"], dims[2]))
    except (KeyError, IndexError, ZeroDivisionError):
        raise ValueError("%s: missing or unreadable dimensions %s" % (name, sorted(r)))

SEARCH = [
    os.environ.get("RCSA_SECTIONS_DIR", ""),
    r"C:\ProgramData\Bentley\Engineering\RAM Connection\*\Database\Sections\United States",
    r"C:\Program Files\Bentley\Engineering\RAM Connection*\Database\Sections\United States",
    r"C:\Program Files\Bentley\Engineering\*\SPAnalytical\AppData\RamConnection\Database\Sections\United States",
    r"C:\Program Files\Bentley\Engineering\*\*\Database\Sections\United States",
]


def sections_dir(explicit=None):
    for pat in [explicit] + SEARCH if explicit else SEARCH:
        if not pat:
            continue
        for d in sorted(glob.glob(pat), reverse=True):
            w = os.path.join(d, "W.sec")
            if os.path.isfile(w) and os.path.getsize(w) > 0:
                return d
    raise FileNotFoundError("RAM Connection 'United States' section folder with a non-empty W.sec not found; "
                            "set RCSA_SECTIONS_DIR")


def lookup(name, folder=None):
    """Row of the section `name` (exact RCSA name, case/space-insensitive) with numeric fields as floats."""
    if _key(name) in _REGISTERED:
        return dict(_REGISTERED[_key(name)])
    folder = sections_dir(folder)
    key = _key(name)
    prefix = rcsa_name(name).split()[0]
    files = [os.path.join(folder, prefix + ".sec")] + glob.glob(os.path.join(folder, "*.sec"))
    for path in files:
        if not os.path.isfile(path):
            continue
        with open(path, encoding="latin-1") as f:
            lines = f.read().splitlines()
        if len(lines) < 2:
            continue
        cols = lines[1].split("\t")
        for ln in lines[2:]:
            vals = ln.split("\t")
            if vals and vals[0].replace(" ", "").upper() == key:
                row = {}
                for c, v in zip(cols, vals):
                    try:
                        row[c] = float(v)
                    except ValueError:
                        row[c] = v.strip()
                row["_file"] = os.path.basename(path)
                return row
    raise KeyError("Section %r not found in %s" % (name, folder))


if __name__ == "__main__":
    import json
    import sys
    out = {}
    for n in sys.argv[1:] or ["W 18X35", "W 14X90"]:
        r = lookup(n)
        out[n] = {k: r[k] for k in ("d", "bf", "tw", "tf", "a", "b", "D", "t") if k in r}
    print(json.dumps({"sections": out}, indent=2))   # ready to paste into the params JSON
