# Family: HSS end-plate splice (`Bentley.AISC.EndPlateBS`, `Bentley.AISC.EndPlateCS`)

> **Beta:** open RCSA questions: EndPlateBS gives zero bending demand for negative M33 and treats
> compression like tension; EndPlateCS templates assign tp = 0.25 in whatever the template name.

Module: `scripts/families/hss_end_plate_splice.py`. Examples: `examples/hss_end_plate_splice_EPBS.json` (beam),
`examples/hss_end_plate_splice_EPCS.json` (column, `"orientation": "column"` = member along global Z).
EndPlateBS/CS accept HSS members only (W sections: "Is not of an allowed type"). Implemented: rectangular/square
HSS, bolts on two sides (one row of `bolts.n` bolts beyond each of two opposite walls), P + V2 + M33.
Bolts on four sides, round HSS (CPL templates): planned.

## Read from RCSA (rcsa-mcp)
Joint type `BEAM_SPLICE`, HSS section e.g. `"HSS_SQR 8X8X1_2"`, material `"A500 GrB rectangular"`.
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("tp", "EndPlateMaterial", "Bolt", "SpaH", "Lev", "Leh", "DistanceToColumn")}
i = {k: c.get_property(k, 0) for k in ("PlateLimitingCase", "BoltsConfiguration", "Nbolts")}
b = {k: c.get_property(k, False) for k in ("BoltsOnFourSides", "ConsiderAsMomentEndPlate")}
loads = c.get_table("Loads")   # Axial, V2, M33
```

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `member.section` | joint members | HSS_SQR / HSS_RECT: `a` = height, `b` = width, `t` = design wall |
| `plate.t`, `plate.width` | `tp`; width not exposed | default max(B, g + 2 Leh); RCSA draws g + 2 Leh (narrower than the HSS) |
| `bolts.dia/n/g/d/lev/leh` | `Bolt`, `Ncol` (CS; BS 4-bolt = 2), `SpaH`, `DistanceToColumn`, `Lev`, `Leh` | bolt rows at H/2 + d |
| `load.P`, `load.V`, `load.M` | `Axial`, `V2`, `M33` (kip-in) | M + = bottom in tension (sagging) |

Model: symmetric half model (rigid mirror plane at the faying surface, grounded compression-only contact,
half bolts k = E At / tp, grounded shear springs), STANDARD shells (6-DOF side walls had a singular drilling
DOF). Stub L = M/V when 1.5 H <= M/V <= 120 in, else 2H + couple. Groups: plate 1, top/bottom walls 2, side
walls 3, contact 4, bolt axial 5, bolt shear 6.

## Compare
| ADINA | RCSA |
|---|---|
| max `bolt_tension` | `EndPlateSpliceMomentDC3BoltsInBending` (on Meq), demand per bolt ~ ratio x phi rn |
| `bolt_shear` | `EndPlateSpliceMomentDC7BoltsInShear` (V / n) |
| `bolt_tension_sum` + contact = P | - |
| peaks EG1 | `EndPlateSpliceMomentDC5EndPlateBending` |

RCSA behaviour observed (joint 19): the moment checks use Meq = M33 + |Axial| x 6.125 in (for HSS 8X8, d 1.5,
Lev 1.25); negative M33 gives zero bending demand and compression is treated like tension. Use positive M33
for the comparison and report the sign behaviour to the RCSA team if it matters.

Reference (EPBS, RCSA joint 19, `EP_BS_3/4PL_4B3/4_Moment`: HSS 8X8X1/2, PL 3/4 A36, 4 x 3/4" A325-N, g 3,
d 1.5, P = 20, V = 20 kip, M = 240 kip-in): RCSA Meq 30.2 kip-ft, bolts in bending 0.94 (~28.0 kip per bolt
on phi rn 29.8), plate bending 0.812, bolt shear 0.279. ADINA (`skill_tests/EPBS`): tension bolts 24.0 kip each
(no-prying estimate P/4 + M / (2 (ybolt + yw)) = 17.9 kip), bolts 48.0 - contact 28.1 = P; bolt shear 4.9 / 5.1
kip; plate peak 55.9 ksi (single-node at the HSS corner), wall peak 34.0 ksi.

EndPlateCS (joint type `COLUMN_SPLICE`, slots `top_member`/`bottom_member`; put the forces on `bottom_member`,
RCSA Loads `Axial`, `V22`, `M33`): tension-only checks (PlateYielding, BoltStrength, ConnectorSupportWeldShear,
ColumnTensionYielding, BeamTensileRupture). Templates `EndPlate_CS_<tp>PL_4B<dia>` give 2 x 4 bolts (Ncol 4,
Nrow 2) but assign tp = 0.25 in whatever the name: set `tp` after assigning.
Reference (EPCS, RCSA joint 20, HSS 8X8X1/2, PL 3/4 A36, 8 x 3/4" A325, g 3, d 1.5, P = 40 kip tension):
RCSA bolt force 5.0 kip (P/8, no prying for this tp), bolt strength 0.168, plate yielding 0.582, weld 0.898.
ADINA (`skill_tests/EPCS`): bolts inner 9.52 / outer 7.38 kip (sum 67.6 = P + contact 27.7): prying adds
~70 % of P; inner bolts 1.9 x P/8 (0.32 of phi rn 29.8). Peaks plate 22.0, walls 26.2 ksi.

## Limits
Elastic; square mid-surface corners; no pretension or hole clearance; plate at least as wide as the HSS.
