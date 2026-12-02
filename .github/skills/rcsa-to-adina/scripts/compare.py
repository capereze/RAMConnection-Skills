"""ADINA vs RCSA comparison table for a validated case.

Usage:
    python compare.py <out_dir> <rcsa.json>

<out_dir> holds model_info.json and validation.json (build.py + validate.py). <rcsa.json> is the RCSA design
result saved in workflow step 1: a list of capacities
    [{"name", "location", "description", "ratio", "solicitation_str", "value_str", "value", "references"}, ...]
(value in kip / kip-in; the *_str fields are for display). Writes <out_dir>/comparison.md and comparison.csv:
every RCSA check, and for the checks the family maps, the ADINA demand on the same basis (per bolt, per shear
plane or per inch of weld) and its ratio to the RCSA capacity on that basis.
RCSA returns `value` in the model units (e.g. kip-ft: a weld capacity in kip/ft); when `value_str` carries a unit
the value is converted from it, so rcsa.json can hold the raw RCSA numbers.
"""
import csv
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import bolt_phi_rn, qty  # noqa: E402

# phi Rn per inch of fillet weld, E70 LRFD, per 1/16 in of weld size.
WELD_KIP_PER_IN_PER_SIXTEENTH = 1.392


def _max(vals):
    vals = [abs(v) for v in vals or []]
    return max(vals) if vals else None


def _weld_peak(results, prefix):
    w = [v["max_interior_kip_per_in"] for k, v in (results.get("welds") or {}).items() if k.startswith(prefix)]
    return max(w) if w else None


def _weld_capacity(params, side):
    d = (params.get("weld_sixteenths") or {}).get(side)
    return WELD_KIP_PER_IN_PER_SIXTEENTH * d if d else None


def _value(c):
    """Capacity in kip-in units: from value_str when it carries a unit, else the raw value."""
    s = c.get("value_str") or ""
    try:
        return qty(s) if any(ch.isalpha() for ch in s) else float(c["value"])
    except ValueError:
        return float(c["value"])


def _bolt(params, key):
    b = params.get(key) or params.get("bolts") or {}
    return (float(b["dia"]), b.get("grade", "A325-N")) if b.get("dia") else None


# RCSA bolt-shear capacity names -> params bolt group; the capacity is compared per shear plane (phi Rn of one
# bolt plane), so an eccentric group (RCSA C < n) shows up in the "RCSA effective planes" column.
BOLT_GROUPS = {"ConnectorBeamBoltShear": "bolts_beam", "ConnectorSupportBoltShear": "bolts_support"}


# family -> [(RCSA capacity name, ADINA quantity, demand(results, info), capacity on the same basis(cap, info))]
MAPS = {
    "single_plate": [
        ("ConnectorBeamBoltShear", "max bolt shear resultant (single shear)",
         lambda r, i: _max([(v * v + h * h) ** 0.5 for v, h in zip(r.get("bolt_shear_vertical") or [],
                                                                 r.get("bolt_shear_horizontal") or [])]),
         lambda c, i: c["value"] / i["params"]["bolts"]["n"]),
        ("ConnectorSupportWeldShear", "plate-to-support weld, interior peak kip/in",
         lambda r, i: _weld_peak(r, "plate_to_support"), lambda c, i: _weld_capacity(i["params"], "support")),
    ],
    "clip_angle": [
        ("ConnectorBeamBoltShear", "max beam bolt shear per plane",
         lambda r, i: _max(r.get("beam_bolt_plane_shear")),
         lambda c, i: c["value"] / (2 * len(i["beam_bolt_rows"])) if i["beam_bolt_rows"] else None),
        ("ConnectorSupportBoltShear", "max support bolt shear",
         lambda r, i: _max(r.get("support_bolt_shear")),
         lambda c, i: c["value"] / (2 * len(i["support_bolt_rows"])) if i["support_bolt_rows"] else None),
        ("ConnectorBeamWeldShear", "beam weld, interior peak kip/in",
         lambda r, i: _weld_peak(r, "beam_"), lambda c, i: _weld_capacity(i["params"], "beam")),
        ("ConnectorSupportWeldShear", "support weld, interior peak kip/in",
         lambda r, i: _weld_peak(r, "support_"), lambda c, i: _weld_capacity(i["params"], "support")),
    ],
    "tee": [
        ("ConnectorBeamBoltShear", "max beam bolt shear (single shear)",
         lambda r, i: _max(r.get("beam_bolt_shear")),
         lambda c, i: c["value"] / len(i["beam_bolt_rows"]) if i["beam_bolt_rows"] else None),
        ("ConnectorSupportBoltShear", "max support bolt shear",
         lambda r, i: _max(r.get("support_bolt_shear")),
         lambda c, i: c["value"] / (2 * len(i["support_bolt_rows"])) if i["support_bolt_rows"] else None),
        ("ConnectorBeamWeldShear", "stem weld, interior peak kip/in",
         lambda r, i: _weld_peak(r, "beam_"), lambda c, i: _weld_capacity(i["params"], "beam")),
        ("ConnectorSupportWeldShear", "flange welds, interior peak kip/in",
         lambda r, i: _weld_peak(r, "support_"), lambda c, i: _weld_capacity(i["params"], "support")),
    ],
    "shear_end_plate": [
        ("ConnectorSupportBoltShear", "max bolt shear",
         lambda r, i: _max(r.get("bolt_shear")),
         lambda c, i: c["value"] / (2 * len(i["bolt_rows"])) if i["bolt_rows"] else None),
        ("ConnectorSupportWeldShear", "support welds, interior peak kip/in",
         lambda r, i: _weld_peak(r, "support_"), lambda c, i: _weld_capacity(i["params"], "support")),
    ],
    "seat": [
        ("ConnectorSupportBoltShear", "max seat-to-column bolt shear",
         lambda r, i: _max((r.get("bolts_seat_col") or {}).get("shear")),
         lambda c, i: c["value"] / (2 * len(i["seat_bolt_rows"])) if i["seat_bolt_rows"] else None),
        ("ConnectorSupportWeldShear", "seat welds, interior peak kip/in",
         lambda r, i: _weld_peak(r, "seat_"), lambda c, i: _weld_capacity(i["params"], "seat")),
    ],
}


def compare(out_dir, rcsa_path):
    info = json.load(open(os.path.join(out_dir, "model_info.json"), encoding="utf-8-sig"))
    val = json.load(open(os.path.join(out_dir, "validation.json"), encoding="utf-8-sig"))
    caps = json.load(open(rcsa_path, encoding="utf-8-sig"))
    for c in caps:
        c["value"] = _value(c)
    results = val.get("results", {})
    maps = {name: (label, dem, cap) for name, label, dem, cap in MAPS.get(info["family"], [])}
    seen = {}
    for c in caps:
        seen[(c.get("location"), c.get("description"))] = seen.get((c.get("location"), c.get("description")), 0) + 1
    rows = []
    for c in sorted(caps, key=lambda c: -c.get("ratio", 0.0)):
        label = (c.get("location") + " - " if c.get("location") else "") + c.get("description", "")
        if seen[(c.get("location"), c.get("description"))] > 1:
            label += " (%s)" % c["name"]       # RCSA gives no location to tell them apart
        row = {"RCSA check": label,
               "name": c["name"], "RCSA ratio": round(c.get("ratio", 0.0), 3),
               "RCSA demand": c.get("solicitation_str", ""), "RCSA capacity": c.get("value_str", ""),
               "reference": c.get("references", ""), "ADINA quantity": "", "ADINA demand": "",
               "capacity, same basis": "", "ADINA ratio": "", "planes (n)": "", "RCSA effective planes": ""}
        if c["name"] in maps:
            label, dem, capf = maps[c["name"]]
            d, k = dem(results, info), capf(c, info)
            if k is None and "/" in (c.get("value_str") or ""):
                k = c["value"]                 # RCSA capacity already per inch (weld kip/in)
            bolt = _bolt(info.get("params", {}), BOLT_GROUPS.get(c["name"], ""))
            if c["name"] in BOLT_GROUPS and bolt and k:
                rn = bolt_phi_rn(*bolt)
                row.update({"planes (n)": int(round(c["value"] / k)),
                            "RCSA effective planes": round(c["value"] / rn, 2)})
                k = rn
            if d is not None:
                row.update({"ADINA quantity": label, "ADINA demand": round(d, 2)})
                if k:
                    row.update({"capacity, same basis": round(k, 2), "ADINA ratio": round(d / k, 3)})
        rows.append(row)
    cols = list(rows[0]) if rows else []
    with open(os.path.join(out_dir, "comparison.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)
    eq = {k: results.get(k) for k in ("X-REACTION_SUM", "Y-REACTION_SUM", "Z-REACTION_SUM") if k in results}
    md = ["# %s: ADINA vs RCSA" % info.get("case", ""), "",
          "ADINA status: %s; reaction sums %s; expected %s" % (val.get("status"), eq, info.get("expected", {})), "",
          "| " + " | ".join(c for c in cols if c != "name") + " |",
          "|" + "---|" * (len(cols) - 1)]
    md += ["| " + " | ".join(str(r[c]) for c in cols if c != "name") + " |" for r in rows]
    md += ["", "ADINA demands are elastic peaks (bolt / shear plane / interior weld node). Bolt shear is compared "
               "with phi Rn of one shear plane (AISC J3.6, grade from params, A325-N by default); RCSA effective "
               "planes = RCSA capacity / phi Rn. Fewer effective planes than planes (n) means RCSA uses an "
               "eccentric (instantaneous center) group: its ratio and the ADINA per-bolt ratio are on different "
               "bases and need not agree. Weld capacity = 1.392 D kip/in (E70)."]
    with open(os.path.join(out_dir, "comparison.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(md) + "\n")
    return rows


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    for r in compare(sys.argv[1], sys.argv[2]):
        print("%-55s RCSA %-6s ADINA %s" % (r["RCSA check"][:55], r["RCSA ratio"], r["ADINA ratio"]))
