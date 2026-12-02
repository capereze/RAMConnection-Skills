# Family: fully welded beam splice (`Bentley.AISC.FullyDWBeamSplice`)

> **Beta:** RCSA assigns the whole moment to the flange welds (1.35 x the elastic flange force in the
> reference): confirm that basis with the RCSA team before presenting the comparison.

Module: `scripts/families/full_weld_splice.py`. Example: `examples/full_weld_splice_FWBS.json`.
Implemented: template "Fully_DW BS": prismatic W beams, same section, welded (flanges and web) to both faces of
an intermediate plate, P + V2 + M33. Apex, tapered and haunched beams: planned.

## Read from RCSA (rcsa-mcp)
Joint type `BEAM_SPLICE` (forces on `right_member`, RCSA Loads `Axial`, `V2`, `M33`).
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("PlateThickness", "PlateMaterial", "BeamTopFlangeWeld", "WebShearWeld")}
i = {k: c.get_property(k, 0) for k in ("BeamTopFlangeWeldType", "BeamTopFlangeWeldD", "BeamBottomFlangeWeldType",
     "BeamBottomFlangeWeldD", "WebShearWeldD")}
```

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `beam.section` | joint members | |
| `plate.t`, `plate.width`, `plate.height` | `PlateThickness`; size not exposed | default bf x d |
| `load.P`, `load.V`, `load.M` | `Axial`, `V2`, `M33` (kip-in) | M + = bottom in tension |

Model: left stub (shares nodes with the plate) and right stub joined to the plate by weld springs
(`SPRING LINES-EDGES`, x/lateral/vertical with output, rotations tied by stiff linear springs). The right stub is
meshed with `NCOINCIDE=SELECTED NCDOMAIN=1` (aui `ncoincide="DOMAIN"`): its flange and web share nodes with each
other but not with the plate. Every edge has an explicit even NDIV (mapped meshes conform). Stubs L = M/V (else
2d + couple), left end fixed. Groups: plate 1, left flange/web 2/3, right flange/web 4/5, weld springs 6-9.

## Compare
| ADINA | RCSA |
|---|---|
| `weld_axial.bottom_flange` / `top_flange` (+ tension) | `BeamFlangeWeldCapacityBottom` / top: Pf = M / (d - tf) + P / 2 |
| `weld_shear_vertical`, `max_node_vertical` | `BeamWebWeldCapacity` (V), `BeamWebWeldYieldStress` |
| `weld_axial.total` = P, `X/Z-REACTION_SUM` | - |

Reference (FWBS, RCSA joint 22, W18X35, PL 1 in A36, P = 20, V = 30 kip, M = 1200 kip-in): RCSA bottom flange
force 79.5 kip (0.906 of the 3/16 fillet 87.7 kip), web weld 0.448, web weld yield 0.718. ADINA
(`skill_tests/FWBS`): bottom flange 58.8 kip, top flange -48.1 kip, web 9.3 kip (sum 20.0 = P), vertical 30.0 kip;
beam theory (M y Af / I + P Af / A) 56.8 / -46.9 kip. RCSA assigns the whole moment to the flanges (1.35 x the
elastic flange force here). Peaks: plate 5.2 ksi, right flange 27.4, web 26.1 ksi.

## Limits
Elastic; plate thickness offset ignored (mid-surfaces meet at the plate); weld size not modelled (stiff springs).
