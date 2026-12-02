"""Section dimensions from the RAM Connection section database (*.sec, tab-separated).

RCSA names sections like "W 18X35"; this returns the row as a dict of floats (d, bf, tw, tf, k, ...).
The database folder is found automatically or given with --sections-dir / RCSA_SECTIONS_DIR.
Dimensions registered with register() (params JSON "sections" table) take precedence, so a build needs no
RCSA install: W/WT {d, bf, tw, tf}, L/LU {a, b, t}, HSS_SQR/HSS_RECT {a (height), b, t (design wall)}.
"""
import glob
import os

_REGISTERED = {}


def _key(name):
    return name.replace(" ", "").upper()


def register(table):
    """table: {section name: {dimension: value}}; replaces any earlier registration."""
    _REGISTERED.clear()
    for name, dims in (table or {}).items():
        _REGISTERED[_key(name)] = dict({k: float(v) for k, v in dims.items()}, _file="params")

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
    prefix = name.split()[0].upper()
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
    import sys
    for n in sys.argv[1:] or ["W 18X35", "W 14X90"]:
        r = lookup(n)
        print(n, {k: r[k] for k in ("d", "bf", "tw", "tf") if k in r})
