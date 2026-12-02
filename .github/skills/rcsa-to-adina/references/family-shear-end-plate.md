# Family: shear end plate, bolted to the support (`Bentley.AISC.EPShearBCF`, `EPShearBCW`, `EPShearBG`)

Module: `scripts/families/shear_end_plate.py`. Examples: `examples/shear_end_plate_EPBCF.json`,
`examples/shear_end_plate_EPBCW.json` (`"support": "column_web"`), `examples/shear_end_plate_EPBG.json`
(`"support": "girder"`, `girder`, `cope` {depth, length = RCSA Dc1 / Ct from the beam end}).
Implemented: `Bolted` = Bolted, beam to column flange, column web or girder (top cope); `Bolted` = Welded
(`"support_side": "welded"`, omit `bolts`, example `examples/shear_end_plate_EPWS.json`): plate welded to the
support along both vertical edges (welds as in `scripts/welds.py`; plate and beam meshed as a DOMAIN so they keep
their own weld-root nodes). Bottom copes: planned.

## Read from RCSA (rcsa-mcp)
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("L", "B", "tp", "DistTopEdge", "Bolt", "SpaH", "SpaV", "Lev",
     "Leh", "EndPlateMaterial")}
n = {k: c.get_property(k, 0) for k in ("Nrow", "PosC", "EndPlateWeldsWeldD")}
```

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `plate.t/length/width` | `tp`, `L`, `B` | |
| `plate.dtop` | `DistTopEdge` | only when `PosC` = 0 (TopLocated); omit for centred |
| `bolts.n/pitch/gage/lev/dia` | `Nrow`, `SpaV`, `SpaH`, `Lev`, `Bolt` | 2 bolts per row at +/- g/2 |
| `basis` | - | inflection at the column face (default, RCSA: no eccentricity), `weld`, `tip` |
| `contact`, `k_contact`, `steps` | - | plate-to-flange compression-only springs (default on) |

Groups: column flange 1, column web 2, flange contact zone 3, plate 4, beam flange 5, beam web 6,
bolts 7, contact springs 8.

## Compare
| ADINA | RCSA |
|---|---|
| `bolt_shear` | `ConnectorSupportBoltShear`, `BoltGroupEffectiveStrengthAtSupport` |
| `bolt_axial` (< 0 = tension, from plate prying) | not checked by RCSA (shear-only design) |
| uniform weld shear V / (2 L) per side (`expected`) | `ConnectorBeamWeldShear`, `BeamRuptureStrengthAtWelds` |
| `welds.support_plate_edge_*` (welded to support) | `ConnectorSupportWeldShear` (`SupportPlateWeldsWeldD`), phi Rn = 1.392 D kip/in |

Reference (EPBCF, RCSA joint 4 of `SP_BCW_BG_verification.rcnx`, template `EP_BCF_1/4PL_3B3/4`:
W18X35 to W14X90, PL 8 x 8.5 x 1/4 A36, 3 rows x 2 bolts 3/4" A325-N, g = 5, s = 3, V = 40 kip):
bolt shears 6.34-6.90 kip (max 6.90 / 17.9 = 0.39; RCSA bolt shear 0.37, uniform 6.67 kip); bolt
tension 1.2-1.5 kip from plate prying, contact 8.3 kip; plate peak 42 ksi, web 55 ksi at the weld ends
(singular). RCSA status OK, critical 0.555 (weld to beam, 2.35 kip/in per side).

## Optional modelling levels (defaults reproduce the verified elastic model)
| JSON | Values | Effect |
|---|---|---|
| `weld_model` | `rigid` (default), `springs` | Plate-to-beam-web weld as springs: `welds.plate_to_beam_web` (force per inch, profile; throat stress with `weld_sixteenths.beam`). Not with `support_side: welded` (one spring weld per model). |

EPBCFW (weld springs, 3/16 weld): 40 kip over 8.5 in, 4.71 kip/in mean, 5.05 interior; 5.05 / 8.35 =
0.60, mean 0.56 vs RCSA weld check 0.555. Bolts 6.1-6.6 kip.

## Limits
Elastic; weld to the beam = shared nodes unless `weld_model: springs`; no hole/bearing deformation; no
pretension.

Welded to the support (EPWS, RCSA joint 34 "EP BCF Welded" with the EPBCF plate, weld 1/8 in = 2.78 kip/in):
RCSA support weld 0.884 (45.2 kip), beam weld 0.589. ADINA (`skill_tests/EPWS`): per edge 19.1 / 19.6 kip
vertical (the other 1.3 kip through the slightly inclined contact springs, 2.5 kip bearing), 2.42 / 2.51 kip/in
mean (0.87 / 0.90), 2.57 interior max (0.92), 5.2 at the end nodes.

BCW (EPBCW, RCSA joint 25 "EP BCW Bolted", same plate/bolts as EPBCF, W14X90 web; same property names): RCSA
ratios identical to BCF (critical 0.555 beam weld shear, bolt group at support 0.373). ADINA (`skill_tests/EPBCW`):
bolt shear 6.3 / 6.9 / 7.1 kip (BCF 6.3 / 6.9 / 6.9), tension 0.6-1.0 kip, plate bearing 5.2 kip (BCF 8.3).

BG (EPBG, RCSA joint 29 "EP BG Bolted", W24X68 girder, cope Dc1 1.09 x Ct 4.47 in): RCSA ratios as BCF.
ADINA (`skill_tests/EPBG`): bolt shear 6.6-6.8 kip, tension 0.6-1.0 kip, plate bearing 4.9 kip.
