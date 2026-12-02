# Family: flange-plated beam splice, bolted (`Bentley.AISC.FPlatedBS`)

> **Beta:** validated on one beam and one column splice only; needs a second reference case each.

Module: `scripts/families/flange_plate_splice.py`. Example: `examples/flange_plate_splice_FPBS.json`.
Implemented: outside top and bottom plates bolted to both beams (nr rows x 2 bolts per side), no interior
plates (`HasDoublePlate` = false). FPlatedBS designs moment + axial only (the web splice is separate), so the
webs are not spliced: left stub fixed, right stub loaded by a pure couple. Welded plates, interior plates,
web splice (SPlateBSCS): planned.

## Read from RCSA (rcsa-mcp)
Joint type `BEAM_SPLICE` (slots `left_member`, `right_member`; forces on the right member).
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("TopFPlateL", "TopFPlateB", "TopFPlateTp", "BottomFPlateL",
     "BottomFPlateB", "BottomFPlateTp", "FPlatedBeamPlateBoltsBolt", "FPlatedBeamPlateBoltsSpah",
     "FPlatedBeamPlateBoltsSpav", "FPlatedTopFPlateLev", "FPlatedBottomFPlateLev", "FPlatedTopef")}
n = {k: c.get_property(k, 0) for k in ("FPlatedBeamPlateBoltsNrow", "FPlatedBeamPlateBoltsBolted")}
```
The `FP BS Welded` template is the first in the list; pick a bolted one (`FP_BS_<t>PL_<n>B<d>`).

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `plate_top.t/length/width/lev` | `TopFPlateTp/L/B`, `FPlatedTopFPlateLev` | plate centred on the splice |
| `plate_bot.*` | `BottomFPlate*`, `FPlatedBottomFPlateLev` | |
| `bolts.n/pitch/gage/dia` | `FPlatedBeamPlateBoltsNrow/Spav/Spah/Bolt` | rows per side, 2 bolts per row |
| `bolts.ef` | `FPlatedTopef` | beam end to the inner bolt row (sets the gap) |
| `load.M`, `load.P` | `M33`, `Axial` | |

Groups: top plate 4, bottom plate 5, beam flanges 6, beam webs 7, bolts 8 (top) and 9 (bottom).

## Compare
| ADINA | RCSA |
|---|---|
| `bolts_top` per side (sum = M / d) | `TopConnectorBeamBoltShear` (uniform M / d / n_bolts) |
| plate force / (B tp) | `TopConnectorBeamTensileYielding` (M / (d + tp)) |

Reference (FPBS, RCSA joint 9 of `SP_BCW_BG_verification.rcnx`, `FP_BS_1/2PL_3B3/4`: W18X35,
PL 16 x 4.5 x 1/2 A36, 3 rows x 2 bolts 3/4" A325-N per side, s = 2, g = 3, M = -1200 kip-in): RCSA OK,
bolt shear 0.631 (67.8 / 6 = 11.3 kip), plate yielding 0.581.
ADINA (`skill_tests/FPBS`): per side 67.9 kip; rows outer / middle / inner 11.5 / 9.4 / 13.0 kip per bolt
(end rows carry more, as expected for a lap splice): max 13.03 / 17.9 = 0.73 vs RCSA 0.63; plate peak
51.6 ksi.

## Limits
Elastic; no plate-to-flange contact, no hole clearance or pretension; webs not spliced.

## Column splice (`Bentley.AISC.CSFPlatesCS`, `"orientation": "column"`)
Same module; column along global Z (bottom stub fixed, top stub loaded). Joint type `COLUMN_SPLICE`
(slots `top_member`, `bottom_member`; put the forces on both members, RCSA reads `Axial`, `M22`, `M33`).
Plates without `lev`: rows from the member end at gap/2 + ef + i s; `length` = full plate length
(2 x `TopFPlateL`). Properties: `B`, `Tp`, `TopFPlateBolts{Nrow,NCol,SpaV,SpaH,Bolt}`, `Topef`, `TopFPlateL`
(and `Bot*`). Only M33 + axial; same top/bottom section (no fillers).
Check the template: `FP_CS_1/2PL_3B3/4` comes with gage 11.5 in on a 7.5 in plate; set `TopFPlateBoltsSpaH`
/ `BotFPlateBoltsSpaH` to 4.5 in.

Reference (FPCS, RCSA joint 10, W14X90 / W14X90, PL 7.5 x 1/2 x 30, 3 rows x 2 bolts 3/4" A325-N per part,
s = 3, g = 4.5, ef = 3, P = -100 kip, M33 = 1800 kip-in): RCSA OK, bolt shear 0.854 for a plate force of
91.7 kip (RCSA's tension-plate force; compression assumed in bearing).
ADINA (`skill_tests/FPCS`, gap 0.5 in, no end bearing): tension plate 75.2 kip per side (M / d + P / 2 =
78.6), bolts 10.7 / 11.5 / 15.4 kip outer / middle / inner: max 15.36 / 17.9 = 0.86 vs RCSA 0.854;
compression plate 176 kip per side (36.7 kip/bolt) because the ends do not bear: not representative of
a finished-to-bear splice.
