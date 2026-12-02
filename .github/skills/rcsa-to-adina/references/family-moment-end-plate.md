# Family: extended moment end plate, beam to column flange (`Bentley.AISC.MEPlateBCF`)

Module: `scripts/families/moment_end_plate.py`. Example: `examples/moment_end_plate_MEPJ1.json`.
Implemented configuration: **4E** (`BEPlateType` = ExtendedBoth, `FourBoltsEndPlate` = Four,
`BoltColumns` = 2, no stiffener, no haunch). Other configurations: say they are not implemented.

## Read from RCSA (rcsa-mcp)
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("Tp", "EndplateMaterial", "Bolt", "SpaH", "Lev", "Leh",
     "BoltsBeamFlangeDistanceInside", "BoltsBeamFlangeDistanceOutside")}
i = {k: c.get_property(k, 0) for k in ("BEPlateType", "FourBoltsEndPlate", "BoltColumns")}
b = {k: c.get_property(k, False) for k in ("IncludeStiffener", "IsExtendedBoltConfiguration")}
loads = c.get_table("Loads")   # V2 and M33 (beam) of the design condition
```

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `beam.section`, `column.section` | joint members | |
| `plate.t` | `Tp` | |
| `plate.width`, `plate.ext` | not exposed | default g + 2 Leh and pfo + Lev (state as assumption) |
| `bolts.dia` | `Bolt` (e.g. 3/4" A325 -> 0.75) | At from UNC threads |
| `bolts.g`, `bolts.lev`, `bolts.leh` | `SpaH`, `Lev`, `Leh` | |
| `bolts.pfo`, `bolts.pfi` | `BoltsBeamFlangeDistanceOutside/Inside` | from the flange faces |
| `load.V` | `Loads` V2 | upward positive (as RCSA joint 1 example) |
| `load.M` | `Loads` M33 x 12 (kip-in) | + = bottom flange in tension; check the RCSA sign |

Stub length = M/V when 1.5d <= M/V <= 120 in; otherwise 2d plus a tip flange couple.

## Compare
| ADINA | RCSA |
|---|---|
| `bolt_tension` (8 values: top outer, top inner, bottom inner, bottom outer; 2 per row) | bolt tension, prying check ratio |
| `bolt_tension_sum` vs `contact_compression_total` (equilibrium of the flange zone) | - |
| `expected.bolt_tension_no_prying` = M / [2 (h0 + h1)] | DG4 bolt force without prying |

Reference (MEPJ1, W21X50 to W14X90, 8 x 3/4", V = 60 kip, M = 200 kip-ft): tension bolts 37.5 (inner),
35.3 (outer) kip; contact 149.1 = bolts 148.8 kip; no-prying 29.6 kip; RCSA critical 0.963 (bolt
tension with prying). Peaks at bolt points (plate 91, flange 103 ksi) are single-node singularities.

## Beam splice (`Bentley.AISC.MEPlateBeamSplice`, template "MEP BS Extended both ways")
Set `"support": "splice"` and omit `column`. Symmetric half model: the mirror end plate is a rigid plane
at the faying surface (x = 0). Contact = grounded compression-only area springs on the plate; bolts =
grounded tension-only springs with half the bolt (k = E At / tp); shear springs grounded; no fixities.
Example: `examples/moment_end_plate_MEPBS.json`.

RCSA names differ from MEPlateBCF for the bolt-to-flange distances:
`OuterTopBoltBeamFlangeDistance`, `InnerTopBoltBeamFlangeDistance`, `InnerBottomBoltBeamFlangeDistance`,
`OuterBottomBeamFlangeDistance` (pfo/pfi). `Tp`, `Bolt`, `SpaH`, `Lev`, `Leh`, `BEPlateType` (3 = both ways)
are the same. The first template returned is an APEX variant: assign "MEP BS Extended both ways" by name.

Reference (MEPBS, RCSA joint 18, W18X35, PL 5/8", 8 x 3/4" A325, g 3.5, pfo = pfi = 1.5, V = 20 kip,
M = 100 kip-ft): tension bolts 23.1 (outer), 17.6 (inner) kip; contact 83.8 = bolts 83.8 kip; no-prying
17.4 kip (RCSA bolt tension 0.582 = 17.4 / 29.8); RCSA prying check 0.658 (19.6 kip). The rigid mirror plane
gives more prying on the outer bolts than the DG4 estimate.

## Optional modelling levels (independent; defaults reproduce the verified elastic model)
| JSON | Values | Effect |
|---|---|---|
| `pretension` | `false` (default), `true` | Bolt springs shifted so F = Tb at zero gap (AISC J3.1 Tb by diameter, A325; `bolts.Tb` overrides). Use for pretensioned / slip-critical bolts (RCSA `Bolt` type). |
| `weld_model` | `rigid` (default), `springs` | Beam-to-plate welds as springs (`k_weld`, `k_weld_rot` = 1e5): `welds.top_flange`, `bottom_flange`, `web` with force per inch and profile. BCF only. |
| `bolt_model` | `rigid` (default), `bearing` | Each bolt becomes a beam to a washer spider on the column flange; vertical shear follows the AISC bearing curve, Rult = nominal min(bolt shear, plate tearout/bearing, flange bearing). Outputs `bolt_shear_vertical` / `_horizontal` per bolt. BCF only. |

MEPJ1P (pretension, Tb = 28 kip): tension bolts 37.5-40.5 kip (snug 35.3-37.6); compression-side bolts
keep about 16 kip; contact 220 = bolts 220 kip.
MEPJ1W (weld springs): bolts unchanged; bottom flange weld 106.9 kip (17.4 kip/in mean), top flange
-93.5 kip, web 36.6 kip vertical; vertical total 60 kip.
MEPJ1B (bearing, Rult 23.9 kip per bolt): vertical bolt shear 6.6-8.5 kip on all 8 bolts (sum 60), tension
bolts 34.7-37.4 kip, contact 146.4 kip. RCSA "Bolts shear" 0.838 assumes the 4 compression-side bolts take
all the shear (15 kip each); ADINA shares it among all 8 (max 8.5 / 17.9 = 0.47) - quote both and the basis.
The tension bolts also carry about 8 kip shear: mention the tension-shear interaction (AISC J3.7).

## Limits
Elastic; pretension only with `pretension: true`; bolts as single-node springs; 4E only; no column
stiffeners/doublers.
