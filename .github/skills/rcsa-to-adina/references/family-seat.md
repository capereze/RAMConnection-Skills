# Family: unstiffened seat, all bolted (`Bentley.AISC.USeatBCF`, `USeatBCW`)

Module: `scripts/families/seat.py`. Examples: `examples/seat_USBCF.json`, `examples/seat_USBCW.json`
(`"support": "column_web"`).
Implemented: seat angle bolted to the column flange or web (nr rows x 2) and to the beam bottom flange (2 bolts),
top angle (`TopAngleLocation` = Top) bolted to the column and to the top flange. Welded to the column
(`SeatPlateBoltsBolted` / `TopPlateBoltsBolted` = Welded): `seat.welded_col` (both vertical edges of the vertical
leg, no top returns) and `top.welded_col` (top toe), welds as in `scripts/welds.py`; example
`examples/seat_USWS.json`. Welded to the beam, side-located top angle, stiffened seats (SSeat*): planned.

## Read from RCSA (rcsa-mcp)
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("SeatAngle", "SeatC", "SeatPlateBoltsBolt", "SeatPlateBoltsSpah",
     "SeatBoltsbeamSpah", "Spav", "Lev", "Leh", "TopAngle", "TopC", "TopPlateBoltsSpah", "TopPlateLeV",
     "TopBoltsbeamSpah", "TopBeamLeh", "Setback")}
n = {k: c.get_property(k, 0) for k in ("Nrow", "SeatPlateBoltsNcol", "SeatBoltsbeamNcol", "TopAngleLocation",
     "SeatPlateBoltsBolted", "SeatBoltsbeamBolted", "TopPlateBoltsBolted", "TopBoltsbeamBolted")}
short = {k: c.get_property(k, True) for k in ("SeatShortSideOnBeam", "TopShortSideOnBeam")}
```
Check the template: `US_BCF_L 4x4x1/2x7_1x2B3/4` has 2 support bolts (bolt shear 1.12 at 40 kip); the
default `US BCF Bolted` gives 4 columns at 2.75 in on an 8 in seat (does not fit).

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `seat.section/length/short_leg_on_beam` | `SeatAngle`, `SeatC`, `SeatShortSideOnBeam` | |
| `seat.nrow/pitch/lev/gage_col` | `Nrow`, `Spav`, `Lev`, `SeatPlateBoltsSpah` | rows from the vertical toe; 2 bolts per row |
| `seat.gage_beam`, `seat.leh_beam` | `SeatBoltsbeamSpah`, - | beam bolts at toe - leh_beam (not an RCSA property; default 1.5) |
| `top.section/length/short_leg_on_beam` | `TopAngle`, `TopC`, `TopShortSideOnBeam` | |
| `top.lev/gage_col/gage_beam/leh_beam` | `TopPlateLeV`, `TopPlateBoltsSpah`, `TopBoltsbeamSpah`, `TopBeamLeh` | 1 row x 2 bolts per leg |
| `basis` | - | M = 0 at the beam end (default), `support`, `tip` |

Groups: column flange 1, column web 2, column contact zones 3, seat vertical/outstanding legs 4/5, top
angle vertical/outstanding legs 6/7, beam flanges 8, bottom flange over the seat 9, beam web 10, bolts
11 (seat-column), 12 (seat-beam), 13 (top-column), 14 (top-beam), contact springs 15 (legs on the column),
16 (beam on the seat).

## Compare
| ADINA | RCSA |
|---|---|
| `bolts_seat_col.shear` | `ConnectorSupportBoltShear` (V / n, seat takes all the shear) |
| `bearing_total`, shear in `bolts_top_*` | RCSA: top angle carries no shear |
| `bolts_seat_col.axial` (< 0 = tension) | not checked |
| beam web peak (EG10) near the seat | `WebLocalYielding`, `BeamWebCrippling` (indicative only) |

Reference (USBCF, RCSA joint 6 of `SP_BCW_BG_verification.rcnx`: W18X35 to W14X90, seat LU 6X4X1/2 x 8,
2 x 2 bolts 3/4" A325-N, top L4X4X1/2 x 4, V = 40 kip): RCSA OK, web crippling 0.93, web local yielding
0.83, support bolt shear 0.559 (10 kip/bolt).
ADINA (`skill_tests/USBCF`): seat bolts 8.8 (bottom) / 7.0 (top) kip shear, top row 6.8 kip tension;
seat bearing 37.4 kip; the top angle takes about 9 kip of shear (top-column bolts 4.5 kip each), so the
max seat bolt ratio is 0.49 vs RCSA 0.56; legs bear on the column with 21 kip. Beam web peak 146 ksi at
the end over the seat (elastic, singular corner): consistent with the high RCSA web ratios.

BCW (USBCW, RCSA joint 26 "US BCW Bolted" with the USBCF properties copied, same names): RCSA as BCF except
support bearing 0.259 (column web). ADINA (`skill_tests/USBCW`): seat bolts 9.2 / 6.9 kip shear, top row 4.4 kip
tension; seat bearing 39.6 kip (top-column bolts 4.1 kip, BCF 4.5); legs on the web 15.3 kip.

Welded to the column (USWS, RCSA joint 35 "US BCF Welded": seat LU 4X3X5/8 x 10 weld 1/2 in (11.1 kip/in), top
L4X4X1/2 x 4 weld 1/4 in, beam bolts 2 + 2 at 3 in, V = 40 kip): RCSA support weld 0.881 (45.4 kip, seat takes all
V), web crippling 0.928. ADINA (`skill_tests/USWS`): seat welds 14.9 / 15.1 kip vertical (5.8 / 6.2 kip/in mean,
0.53-0.56; 5.6-5.7 interior, 19.6 at the bottom end nodes), top toe weld 9.1 kip (2.4 kip/in mean); seat bearing
34.4 kip; seat-to-beam bolts 10.8 kip.

## Limits
Elastic; snug bolts without hole clearance (the top angle picks up shear it would not with slotted or
oversized holes); bearing length not reported.
