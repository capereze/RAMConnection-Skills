# Family: column base plate (`Bentley.AISC.BasePlate`)

Module: `scripts/families/base_plate.py`. Example: `examples/base_plate_BPJ4.json`.
Implemented: rectangular plate, W column centred, axial + major-axis moment, anchors from the RCSA
anchor table, concrete as springs. Shear, minor-axis moment, pedestal solids: not modelled.

## Read from RCSA (rcsa-mcp)
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
geo = {k: c.get_property(k, "") for k in ("BasePlateLongitudinalDim", "BasePlateTransversalDim",
       "BasePlateThickness", "Anchor", "AnchorsLength", "SupportGroutThickness")}
anchors = c.get_table("AnchorCoordinates")     # XCoord = transverse (B), YCoord = longitudinal (N)
loads = c.get_table("Loads")                   # ColAxial (- = compression), ColM33
dr = c.design()                                # anchor tension, bearing, plate ratios
```
Check `BasePlateShape` = Rectangular, `ColumnLongitudinalOffset`/`ColumnTransversalOffset` = 0.

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `column.section` | joint column | |
| `plate.N`, `plate.B`, `plate.t` | `BasePlateLongitudinalDim`, `...TransversalDim`, `...Thickness` | N along the column depth |
| `anchors.coords` | `AnchorCoordinates` as [YCoord, XCoord] | model x = RCSA Y (longitudinal) |
| `anchors.dia` | `Anchor` name (1-1/2" -> 1.5) | |
| `anchors.grout` | `SupportGroutThickness` | stretch length = grout + t + 8 d unless `stretch_length` |
| `load.P` | -`ColAxial` | compression positive |
| `load.M` | `ColM33` x 12 | + = tension on the -x flange |
| `bearing_cap` | phi 0.85 fc' sqrt(A2/A1) | optional, ksi |
| `plate_fy` | plate material Fy | optional bilinear plate |
| `steps`, `max_factor` | - | load ramp (use >= 20 steps with cap/plasticity) |

## Compare
| ADINA | RCSA |
|---|---|
| `anchor_tension_max` and per-anchor list | anchor tension per anchor, steel/breakout/pullout ratios via T |
| `bearing_peak_uncapped` = k (-uz min) | bearing stress (uniform block) |
| plate `EFFECTIVE_STRESS` | plate flexure ratio |

Reference (BPJ4, W12X96, 22 x 22 x 2.5 in, 4 x 1-1/2" anchors, P = 376 kip, M = 300 kip-ft):
anchors 37.3 kip (RCSA 38.3); bearing peak 3.26 ksi (RCSA 2.21 uniform); plate 33 ksi. With
`bearing_cap` = 2.21 and `plate_fy` = 36: anchors 43.5 kip, plate 36.6 ksi (first yield).

## Optional modelling levels (defaults reproduce the verified elastic model)
| JSON | Values | Effect |
|---|---|---|
| `weld_model` | `rigid` (default), `springs` | Column-to-plate welds as springs: `welds.flange_minus_x`, `flange_plus_x`, `web` (force per inch, profile; throat with `weld_sixteenths`). |

BPJ4W (weld springs): anchors 37.7 kip (rigid 37.3); compression flange weld -441 kip (37 kip/in mean,
47.6 interior), tension flange +125.8 kip, web -60 kip. The springs carry the compression that in reality
bears directly on the plate; compare the tension flange weld with the RCSA weld check.

## Limits
Concrete as springs (k = 150 kip/in^3 assumed); breakout/pullout not modelled (check T against ACI
capacities); anchors snapped to column grid lines within 0.25 in (reported).
