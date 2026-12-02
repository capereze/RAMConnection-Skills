"""Build an ADINA AUI input (.in) and a post-processing batch (.plo) for an RCSA connection.

Usage:
    python build.py <family> <params.json> <out_dir> [--sections-dir DIR]

Writes <out_dir>/<case>.in, <out_dir>/post.plo and <out_dir>/model_info.json, where <case> is
params["name"]. The .in starts with DATABASE NEW and ends with ADINA FILE=<case>.dat, so opening it in
the AUI (File > Open Batch) builds the model and writes the solver data file.
"""
import argparse
import importlib
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "families"))
import sections  # noqa: E402
from common import precheck  # noqa: E402

FAMILIES = {
    "single_plate": "single_plate",
    "moment_end_plate": "moment_end_plate",
    "base_plate": "base_plate",
    "clip_angle": "clip_angle",
    "shear_end_plate": "shear_end_plate",
    "tee": "tee",
    "seat": "seat",
    "flange_plate": "flange_plate",
    "direct_weld": "direct_weld",
    "flange_plate_splice": "flange_plate_splice",
    "cap_plate": "cap_plate",
    "gusset": "gusset",
    "web_plate_splice": "web_plate_splice",
    "hss_end_plate_splice": "hss_end_plate_splice",
    "angle_splice": "angle_splice",
    "full_weld_splice": "full_weld_splice",
}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("family", choices=sorted(FAMILIES))
    ap.add_argument("params")
    ap.add_argument("out_dir")
    ap.add_argument("--sections-dir")
    a = ap.parse_args(argv)

    with open(a.params, encoding="utf-8-sig") as f:
        params = json.load(f)
    fam = importlib.import_module(FAMILIES[a.family])
    warnings = precheck(params)
    for w in warnings:
        print("GEOMETRY WARNING: " + w)
    try:
        sections.register(params.get("sections"))
        model, info = fam.build(params, a.sections_dir)
    except (ValueError, KeyError) as e:
        sys.exit("GEOMETRY CHECK FAILED (%s): %s\nThe RCSA inputs in %s do not describe a buildable connection. "
                 "RCSA may not flag this: report it to the user with the RCSA values involved and ask "
                 "before changing any value." % (a.family, e, a.params))
    info["geometry_warnings"] = warnings

    case = params["name"]
    if " " in os.path.abspath(a.out_dir):
        print("WARNING: the AUI rejects paths with spaces; use an output folder without spaces.")
    os.makedirs(a.out_dir, exist_ok=True)
    model.write(os.path.join(a.out_dir, case + ".in"), case + ".dat")
    with open(os.path.join(a.out_dir, "post.plo"), "w", encoding="ascii", newline="\n") as f:
        f.write(fam.plo(case))
    info.update({"family": a.family, "case": case, "params": params,
                 "counts": {"points": len(model.pts), "lines": len(model.lines), "surfaces": len(model.surfs)}})
    with open(os.path.join(a.out_dir, "model_info.json"), "w", encoding="utf-8") as f:
        json.dump(info, f, indent=2)
    print(json.dumps({"in": os.path.join(a.out_dir, case + ".in"), "counts": info["counts"]}, indent=2))


if __name__ == "__main__":
    main()
