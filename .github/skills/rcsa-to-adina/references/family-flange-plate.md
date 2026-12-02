# Family: flange-plated moment connection, bolted (`Bentley.AISC.FPlatesBCF`)

Module: `scripts/families/flange_plate.py`. Example: `examples/flange_plate_FPBCF.json`.
Implemented: top and bottom plates bolted to the beam flanges (nr rows x 2 bolts), welded to the column
flange, no column stiffeners/doublers, not wrap-around. FPlatesBCF designs moment + axial only (the shear
connection is separate in RCSA), so the beam web is left unconnected and the stub carries a pure couple.
Welded plates, stiffeners, BCW, opposite beam: planned.

## Read from RCSA (rcsa-mcp)
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("TopFPlateL", "TopFPlateB", "TopFPlateTp", "BottomFPlateL",
     "BottomFPlateB", "BottomFPlateTp", "FPlateBeamPlateBoltsBolt", "FPlateBeamPlateBoltsSpah",
     "FPlateBeamPlateBoltsSpav", "FPlateTopFPlateLev", "FPlateBottomFPlateLev", "Setback")}
n = {k: c.get_property(k, 0) for k in ("FPlateBeamPlateBoltsNrow", "FPlateBeamPlateBoltsBolted",
     "TransverseStiffenersLocation", "WebPanelZoneStiffenersType")}
loads = c.get_table("Loads")          # Axial, M33 (kip*in)
```

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `plate_top.t/length/width/lev` | `TopFPlateTp/L/B`, `FPlateTopFPlateLev` | rows at L - Lev - i s from the column face |
| `plate_bot.*` | `BottomFPlate*`, `FPlateBottomFPlateLev` | |
| `bolts.n/pitch/gage/dia` | `FPlateBeamPlateBoltsNrow/Spav/Spah/Bolt` | 2 bolts per row |
| `load.M`, `load.P` | `M33` (negative = hogging), `Axial` | |

Groups: column flange 1, column web 2, top plate 4, bottom plate 5, beam flanges 6, beam web 7,
bolts 8 (top) and 9 (bottom).

## Compare
| ADINA | RCSA |
|---|---|
| `bolts_top_sum` | flange force M / d (`TopConnectorBoltGroupStrength` solicitation) |
| max of `bolts_top` | `TopConnectorBeamBoltShear` (uniform M / d / n_bolts) |
| plate force / (B tp) | `TopConnectorBeamTensileYielding` (M / (d + tp)) |
| column web / flange peaks | `StiffenerRightLocalWebYielding`, `StiffenerTopRightFlangeLocalBending` (indicative) |

Reference (FPBCF, RCSA joint 7 of `SP_BCW_BG_verification.rcnx`, `FP BCF Bolted`: W18X35 to W14X90,
PL 7.5 x 5 x 3/8 A36, 2 x 2 bolts 3/4" A325-N per plate, M = -1200 kip-in): RCSA OK, critical
tensile rupture 0.958, bolt shear 0.947 (67.8 / 4 = 16.95 kip/bolt), plate yielding 0.911.
ADINA (`skill_tests/FPBCF`): bolt sum 67.7 kip per plate (= M / d); row nearest the column 18.2 kip,
outer row 15.7 kip (uneven: max 18.18 / 17.9 = 1.02 vs RCSA 0.947); plate peaks 78-79 ksi and column web
84 ksi at weld/spider singularities (nominal plate stress 35.4 ksi).

## Optional modelling levels (defaults reproduce the verified elastic model)
| JSON | Values | Effect |
|---|---|---|
| `weld_model` | `rigid` (default), `springs` | Flange-plate-to-column welds as springs: `welds.plate_top_to_column`, `plate_bot_to_column` (force per inch, profile). |

FPBCFW (weld springs): bolts unchanged; 66.4 kip per plate weld, 13.4 kip/in mean, peak 33.7 kip/in on the
column web line (flange local bending concentrates the force there).

## Limits
Elastic; no plate-to-flange contact, no hole clearance or pretension; no column stiffeners.
