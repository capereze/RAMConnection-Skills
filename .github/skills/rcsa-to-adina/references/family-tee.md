# Family: single tee (WT), bolted or welded (`Bentley.AISC.TeeBCF`, `TeeBCW`, `TeeBG`)

> **Beta:** the elastic stem reaches yield at the reference loads (forces past that point are indicative), and
> RCSA TeeBG halves the beam-side bolt capacity compared with BCF, which the ADINA bolt forces do not support
> (open question to the RCSA team).

Module: `scripts/families/tee.py`. Examples: `examples/tee_STBCF.json`, `examples/tee_STBCW.json`
(`"support": "column_web"`), `examples/tee_STBG.json` (`"support": "girder"`), `examples/tee_STWB.json` (stem
welded to the beam), `examples/tee_STWS.json` (flange welded to the column).
Implemented: one bolt column on the stem when bolted, beam to column flange, column web or girder (top cope).
`"beam_side": "welded"` (`BeamPlateBoltsBolted` = Welded, `BeamPlateWeldsArrangef` = Lateral: one vertical weld
along the stem toe) or `"support_side": "welded"` (`SupportPlateBoltsBolted` = Welded: both flange toes), welds as
in `scripts/welds.py` (see the clip angle family). BottomLateral/Full stem welds, TeeBracket: planned.
RCSA template name typo: the welded-support template is `"ST BCFWeld support Bolt beam"` (no space).

## Read from RCSA (rcsa-mcp)
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("Tee", "Length", "DistTopEdge", "BeamPlateBoltsBolt",
     "BeamPlateBoltsSpaH", "BeamPlateBoltsSpaV", "BeamSidePlateLev", "BeamSidePlateLeh",
     "SupportPlateBoltsBolt", "SupportPlateBoltsSpaV", "SupSidePlateLev", "SupSidePlateLeh", "Setback")}
n = {k: c.get_property(k, 0) for k in ("PosC", "BeamPlateBoltsNrow", "BeamPlateBoltsNcol", "SupportPlateBoltsNrow")}
```
Check the template: `ST_BCF_WT 5x16.5_3B3/4` comes with `Length` 6 in for 3 rows at 3 in (needs 8.5 in).

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `tee.section`, `tee.length`, `tee.dtop` | `Tee`, `Length`, `DistTopEdge` (only `PosC` = 0) | WT dims from the section database |
| `bolts_beam.n/pitch/lev/leh/dia` | `BeamPlateBoltsNrow/SpaV`, `BeamSidePlateLev/Leh`, `BeamPlateBoltsBolt` | Leh from the stem tip |
| `bolts_support.n/pitch/lev/gage/dia` | `SupportPlateBoltsNrow/SpaV`, `SupSidePlateLev`, `BeamPlateBoltsSpaH`, `SupportPlateBoltsBolt` | gage = `BeamPlateBoltsSpaH` (no support SpaH) |
| `basis` | - | inflection at the beam bolt line (default), `support`, `tip` |
| `contact`, `k_contact`, `steps` | - | tee flange to column flange, compression only (default on) |
| `lateral_brace` | - | beam tip flanges fixed out of plane (default on; little effect) |

Groups: column flange 1, column web 2, flange contact zone 3, tee flange 4, stem 5, beam flange 6,
beam web 7, beam-side bolts 8, support-side bolts 9, contact springs 10.

## Compare
| ADINA | RCSA |
|---|---|
| `beam_bolt_shear` (single shear) | `ConnectorBeamBoltShear`, `BoltGroupEffectiveStrength` |
| `support_bolt_shear` | `ConnectorSupportBoltShear`, `ConnectorSupportOutOfPlaneShear` |
| `support_bolt_axial` (< 0 = tension, includes prying) | `ConnectorSupportOutOfPlaneTension` (T without prying), `ConnectorBoltTensionPryingAction` |
| `welds.<name>` (F on the member, kip/in max / interior / mean) | `ConnectorBeamWeldShear`, `ConnectorSupportWeldShear`; phi Rn = 1.392 D kip/in |

Reference (STBCF, RCSA joint 5 of `SP_BCW_BG_verification.rcnx`: W18X35 to W14X90, WT5X16.5 x 8.5 in
A36, 3 rows 3/4" A325-N each side, g = 5.5, V = 40 kip):
- RCSA: NO GOOD, prying 1.596 (T = 8.655 kip/bolt, available with prying 5.42); stem block shear 0.90;
  beam-side group 0.82; beam bolt shear 0.745 (13.3 kip/bolt).
- ADINA (`skill_tests/STBCF`): beam bolts 13.3 / 15.8 / 11.1 kip (bottom/middle/top; max 0.88);
  support bolt tension 1.2-1.5 / 5.7-6.0 / 13.7-14.6 kip (bottom/middle/top), i.e. top row ~1.65 x the
  RCSA T: strong prying, consistent with the RCSA prying failure; tee-to-column bearing 43 kip.
- Stem peak 143 ksi: out-of-plane bending from the single-shear offset (tw/2 + tws/2) plus spiders;
  not an RCSA check.

## Limits
Elastic (the stem would yield at this load); one bolt column on the stem; no pretension; welds are stiff
springs (weld end nodes peak).

Welded (RCSA joints 32 "ST BCF Bolt support Weld beam", 33 "ST BCFWeld support Bolt beam", same tee/bolts as
STBCF, V = 40 kip):
- STWB (stem weld 1/4 in, phi Rn 5.57 kip/in): RCSA beam weld 0.845, support bolt prying 2.147 (NG, 11.6 kip per
  bolt). ADINA (`skill_tests/STWB`): stem weld 40.0 kip vertical, 4.89 kip/in mean (0.88), 5.47 interior / 6.67
  end node; support bolts tension up to 19.8 kip (top row, > RCSA 11.6: confirms the NG prying), bearing 59.7 kip.
- STWS (flange welds 3/16 in, phi Rn 4.18 kip/in): RCSA support weld 0.815. ADINA (`skill_tests/STWS`): per toe
  ~20 kip vertical, 10-11 kip off the flange and +/-17-19 kip lateral (the welded toes hold the flange, which
  wants to spread); 4.0-4.2 kip/in mean (~1.0), 8.1-8.3 interior / 17-19 end-node peaks; beam bolts 11.1-15.7 kip.

BCW (STBCW, RCSA joint 24 "ST BCW All bolted", same tee/bolts as STBCF, W14X90 web; same property names): RCSA
ratios identical to BCF. ADINA (`skill_tests/STBCW`): beam bolts 12.9 / 15.7 / 11.4 kip (BCF 13.3 / 15.8 / 11.1);
support bolts tension 1.1-13.4 kip, bearing 34.5 kip (BCF 43.0). The support-bolt resultants (up to 25.8 kip)
are dominated by self-equilibrating horizontal pairs per row: the web
dishes under the bolt tension and the bending-stiff bolt beams between spidered plies take it as shear. Compare
the vertical components; real bolts in clearance holes would not develop those pairs.

BG (STBG, RCSA joint 28 "ST BG All bolted", W24X68 girder, top cope Dc1 1.09 x Ct 3.98 in from the beam end;
`"support": "girder"`, `girder`, `cope`): RCSA NG: beam bolt shear 1.47 (capacity 27.2 kip, half of the BCF
53.7 kip), bolt group 1.567, beam bearing 1.16. ADINA (`skill_tests/STBG`): beam bolts 13.2 / 15.6 / 11.3 kip
(sum 40, max 0.87 of phi rn 17.9: same as BCF); support bolts tension 1.7-15.2 kip, bearing 47.1 kip. The halved
RCSA beam-side capacity for BG is not reflected in the elastic bolt forces: check the RCSA BG basis.
