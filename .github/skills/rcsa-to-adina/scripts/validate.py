"""Validate a generated case with a local ADINA installation (batch, no GUI).

Usage:
    python validate.py <out_dir> [--adina-bin DIR] [--no-solve]

Steps: (1) run the .in through the batch AUI and fail on any INPUT ERROR / ERROR in the log,
(2) run the solver (adinas detaches, so the .msg file is polled), (3) run post.plo and print the
family summary. Results are written to <out_dir>/validation.json.
"""
import argparse
import glob
import importlib
import json
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "families"))


def adina_bin(explicit=None):
    cands = [explicit] if explicit else sorted(glob.glob(r"C:\Program Files\Bentley\ADINA\*\bin"), reverse=True)
    for d in cands:
        if d and os.path.isfile(os.path.join(d, "aui.exe")):
            return d
    raise FileNotFoundError("ADINA bin folder with aui.exe not found; pass --adina-bin")


def run_aui(bin_dir, cwd, script):
    subprocess.run([os.path.join(bin_dir, "aui.exe"), "-b", "-s", script], cwd=cwd, check=False)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("out_dir")
    ap.add_argument("--adina-bin")
    ap.add_argument("--no-solve", action="store_true")
    ap.add_argument("--memory", default="2000MB")
    ap.add_argument("--threads", default="4")
    ap.add_argument("--timeout", type=float, default=3600.0)
    a = ap.parse_args(argv)

    d = os.path.abspath(a.out_dir)
    info = json.load(open(os.path.join(d, "model_info.json"), encoding="utf-8-sig"))
    case = info["case"]
    b = adina_bin(a.adina_bin)
    report = {"case": case}

    # 1) Pre-processing: echo the .in into a log and scan it for input errors.
    check = os.path.join(d, "_check.in")
    with open(check, "w", encoding="ascii", newline="\n") as f:
        f.write("FILEECHO OPTION=FILE FILE='_check.ilg'\nFILELOG OPTION=FILE FILE='_check.ilg'\n")
        f.write(open(os.path.join(d, case + ".in"), encoding="ascii").read())
        f.write("QUIT IMMEDIATE=YES\n")
    for old in (case + ".dat", "_check.ilg"):
        if os.path.exists(os.path.join(d, old)):
            os.remove(os.path.join(d, old))
    run_aui(b, d, "_check.in")
    log = open(os.path.join(d, "_check.ilg"), encoding="latin-1").read() if os.path.exists(os.path.join(d, "_check.ilg")) else ""
    # Unmeshed surfaces only raise a warning but leave holes in the model: treat them as errors.
    errors = [ln.strip() for ln in log.splitlines() if "ERROR" in ln or "modify mesh density" in ln]
    report["input_errors"] = errors[:20]
    report["dat_written"] = os.path.exists(os.path.join(d, case + ".dat"))
    if errors or not report["dat_written"]:
        report["status"] = "FAIL (pre-processing)"
        json.dump(report, open(os.path.join(d, "validation.json"), "w"), indent=2)
        print(json.dumps(report, indent=2))
        return 1
    if a.no_solve:
        report["status"] = "OK (pre-processing only)"
        json.dump(report, open(os.path.join(d, "validation.json"), "w"), indent=2)
        print(json.dumps(report, indent=2))
        return 0

    # 2) Solve: adinas detaches, so poll the .msg file for the end of the job.
    for ext in (".msg", ".out", ".por", ".res"):
        p = os.path.join(d, case + ext)
        if os.path.exists(p):
            os.remove(p)
    subprocess.run([os.path.join(b, "adinas.exe"), "-b", "-q", "-mm", a.memory, "-t", a.threads, case],
                   cwd=d, check=False)
    t0, msg = time.time(), ""
    while time.time() - t0 < a.timeout:
        p = os.path.join(d, case + ".msg")
        msg = open(p, encoding="latin-1").read() if os.path.exists(p) else ""
        if re.search(r"Job (Completed|Canceled)", msg):
            break
        time.sleep(3)
    m = re.search(r"ENDCODE=(\d+)", msg)
    report["endcode"] = int(m.group(1)) if m else None
    report["solution"] = "successful" if "Solution successful" in msg else "not successful"
    if report["endcode"] != 0:
        report["status"] = "FAIL (solution)"
        report["msg_tail"] = msg.splitlines()[-15:]
        json.dump(report, open(os.path.join(d, "validation.json"), "w"), indent=2)
        print(json.dumps(report, indent=2))
        return 1

    # 3) Post-processing (remove the old listing so a failed post run cannot be read as current results).
    for old in ("post.pls", "post.plg"):
        if os.path.exists(os.path.join(d, old)):
            os.remove(os.path.join(d, old))
    run_aui(b, d, "post.plo")
    fam = importlib.import_module(info["family"])
    if info.get("welds") and isinstance(getattr(fam, "_LAST", None), dict):
        fam._LAST["welds"] = [w["name"] for w in info["welds"]]   # weld names for summarize()
        fam._LAST["weld_throats"] = {w["name"]: w["throat"] for w in info["welds"] if w.get("throat")}
    pls = open(os.path.join(d, "post.pls"), encoding="latin-1").read()
    report["results"] = fam.summarize(pls)
    report["status"] = "OK"
    json.dump(report, open(os.path.join(d, "validation.json"), "w"), indent=2)
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
