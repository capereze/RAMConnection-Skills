"""Regression check: rebuild every example and compare its .in with the recorded reference hash.

Usage:
    python regress.py              # compare with examples/reference_hashes.json
    python regress.py --update     # record the current builds as the reference (after validating them in ADINA)
    python regress.py --against C:/Dev/adina-work/skill_tests   # compare with <dir>/*/<case>.in files instead

The family is taken from the example file name: <family>_<CASE>.json.
"""
import argparse
import glob
import hashlib
import importlib
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "families"))
from build import FAMILIES  # noqa: E402
import sections  # noqa: E402

EXAMPLES = os.path.join(HERE, "..", "examples")
REF = os.path.join(EXAMPLES, "reference_hashes.json")


def family_of(path):
    stem = os.path.splitext(os.path.basename(path))[0]
    keys = [k for k in FAMILIES if stem.startswith(k + "_")]
    return max(keys, key=len) if keys else None


def build_text(family, params, sections_dir):
    fam = importlib.import_module(FAMILIES[family])
    sections.register(params.get("sections"))
    model, _ = fam.build(params, sections_dir)
    return model.text(params["name"] + ".dat")


def sha(text):
    return hashlib.sha256(text.encode("ascii")).hexdigest()


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--update", action="store_true")
    ap.add_argument("--against")
    ap.add_argument("--sections-dir")
    a = ap.parse_args(argv)

    refs = {}
    if os.path.isfile(REF):
        with open(REF, encoding="utf-8") as f:
            refs = json.load(f)
    new, failed = {}, 0
    for path in sorted(glob.glob(os.path.join(EXAMPLES, "*.json"))):
        family = family_of(path)
        if family is None:
            continue
        name = os.path.basename(path)
        with open(path, encoding="utf-8-sig") as f:
            params = json.load(f)
        try:
            text = build_text(family, params, a.sections_dir)
        except Exception as e:  # report and continue with the other examples
            print("ERROR     %-45s %s" % (name, e))
            failed += 1
            continue
        h = new[name] = sha(text)
        if a.update:
            print("RECORDED  %s" % name)
            continue
        if a.against:
            hits = glob.glob(os.path.join(a.against, "*", params["name"] + ".in"))
            refs_here = {sha(open(p, encoding="ascii", errors="replace").read()): p for p in hits}
            status = "SAME" if h in refs_here else ("DIFFERENT" if hits else "NO REF")
        else:
            status = "SAME" if refs.get(name) == h else ("DIFFERENT" if name in refs else "NO REF")
        failed += status != "SAME"
        print("%-9s %s" % (status, name))
    if a.update:
        with open(REF, "w", encoding="utf-8", newline="\n") as f:
            json.dump(new, f, indent=1, sort_keys=True)
        print("%d references written to %s" % (len(new), os.path.normpath(REF)))
    else:
        print("%d example(s) not matching" % failed)
    return 1 if failed and not a.update else 0


if __name__ == "__main__":
    sys.exit(main())
