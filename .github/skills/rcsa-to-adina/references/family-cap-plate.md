# Family: column cap plate (`Bentley.AISC.CapPlateCC`)

> **Beta:** one configuration (bolts outside the flanges, longitudinal beam) and one reference case.

Module: `scripts/families/cap_plate.py`. Example: `examples/cap_plate_CPCC.json`.
Implemented: cap plate welded on a W column (`SupportOrientation` = Longitudinal), beam bottom flange bolted
to it with 2 bolts at pf beyond each column flange (`BoltsInsideFlanges` = false), no stiffeners (`Ns` = 0).
Bolts inside the flanges, transversal column, beam stiffeners: planned.

## Read from RCSA (rcsa-mcp)
Joint type `COLUMN_CAP` (slots `column`, `beam`; forces on the column: axial, m33, v2).
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("Tp", "Bolt", "Lev", "Leh", "Pf", "SpaV", "CapPlateMaterial")}
n = {"inside": c.get_property("BoltsInsideFlanges", False), "Ns": c.get_property("Ns", 0),
     "orient": c.get_property("SupportOrientation", 0)}
loads = c.get_table("Loads")          # Axial, M33, V22
```

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `cap.t`, `cap.length`, `cap.width` | `Tp`, - | length default 2 (dc/2 + pf + Leh), width default max(bfc, g + 2 Lev) |
| `bolts.pf/gage/lev/leh/dia` | `Pf`, `SpaV`, `Lev`, `Leh`, `Bolt` | pf from the column flange outer face |
| `load.P/M/V` | `Axial` (< 0 compression), `M33`, `V22` | applied at the column bottom; M > 0 tensions the +x flange |

Groups: column flanges 1, column web 2, cap plate 3, beam bottom flange over the plate 4, other beam
flanges 5, beam web 6, bolts 7, bearing springs 8. Beam stub ends fixed.

## Compare
| ADINA | RCSA |
|---|---|
| `bolt_axial` on the tension side (< 0 = tension) | `ConnectorBoltTensionPryingAction` (T = M / d + P / 2 per side) |
| `bearing_total`, beam web peak (EG6) | `WebLocalYielding`, `BeamWebCrippling`, `BeamWebCompressionBuckling` (indicative) |
| `bolt_shear` | not checked by RCSA for this load (comes from the beam bending the bottom flange) |

Reference (CPCC, RCSA joint 11 of `SP_BCW_BG_verification.rcnx`, `CP_1 1/4PL_2B1`: W18X35 on W10X49,
PL 1-1/4 A36, 2 + 2 bolts 1" A325, pf = 1.625, g = 5.5, P = -80 kip, M33 = 700 kip-in, V = 5 kip): RCSA
NO GOOD (beam web compression buckling 2.51, crippling 1.27, local yielding 0.85; T = 30 kip, bolt
prying 0.283, beam flange prying 0.698).
ADINA (`skill_tests/CPCC`, V = 0): tension-side bolts 12.5 kip each (24.9 total vs RCSA 30, elastic
34.2 with the flange arm dc - tf: the bearing spreads beyond the compression flange); bearing 107 kip;
bolt shear 13-16 kip from the beam bending (no friction modelled); beam web peak 59 ksi over the compression
flange (buckling needs a buckling/nonlinear run).

## Limits
Elastic, small displacement (no web buckling); no friction between beam and plate; no stiffeners.
