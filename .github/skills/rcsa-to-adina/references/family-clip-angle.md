# Family: double clip angle, bolted or welded (`Bentley.AISC.CAngleBCF`, `CAngleBCW`, `CAngleBG`)

Module: `scripts/families/clip_angle.py`. Examples: `examples/clip_angle_DABCF.json`, `examples/clip_angle_DABCW.json`,
`examples/clip_angle_DABG.json`, `examples/clip_angle_DAWB.json` (welded to beam), `examples/clip_angle_DAWS.json`
(welded to support).
Implemented: `Double` = true, one bolt column per bolted leg, beam to column flange, column web
(`"support": "column_web"`, beam flange clear of the column flanges) or girder web (`"support": "girder"`, top
flush, beam top cope required). Either leg welded: `"beam_side": "welded"` (`BeamPlateBoltsBolted` = Welded,
AISC weld A: toe + top/bottom returns to the beam end) or `"support_side": "welded"` (`SupportPlateBoltsBolted` =
Welded, weld B along the outstanding-leg toes, top return not modelled). Single angle: planned.
`support_face()`, `contact_t()` and `beam_cope()` in this module are shared by the tee, shear end plate and
seat families.

## Read from RCSA (rcsa-mcp)
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("Angle", "Length", "DistTopEdge", "BeamPlateBoltsBolt",
     "BeamPlateBoltsSpaV", "BeamSidePlateLev", "BeamSidePlateLeh", "SupportPlateBoltsBolt",
     "SupportPlateBoltsSpaV", "SupSidePlateLev", "SupSidePlateLeh", "Setback")}
n = {k: c.get_property(k, 0) for k in ("BeamPlateBoltsNrow", "BeamPlateBoltsNcol",
     "SupportPlateBoltsNrow", "SupportPlateBoltsNcol")}
short_on_beam = c.get_property("ShortSideOnBeam", True)
```

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `angle.section`, `angle.length` | `Angle`, `Length` | L or LU name; legs from the section database |
| `angle.short_leg_on_beam` | `ShortSideOnBeam` | |
| `angle.dtop` | `DistTopEdge` | only when `PosC` = TopLocated; omit for centred |
| `bolts_beam.n/pitch/lev/leh/dia` | `BeamPlateBoltsNrow/SpaV`, `BeamSidePlateLev/Leh`, `BeamPlateBoltsBolt` | Leh = angle toe to bolt |
| `bolts_support.*` | `SupportPlateBolts*`, `SupSidePlateLev/Leh` | bolt at toe - Leh on each outstanding leg |
| `basis` | - | inflection at the beam bolt line (default) |
| `contact`, `k_contact`, `steps` | - | leg-to-flange compression-only springs (default on, 10,000 kip/in^3, 10 steps) |
| `beam_side`, `support_side` = `"welded"` | `BeamPlateBoltsBolted`, `SupportPlateBoltsBolted` = Welded (2) | drop the matching `bolts_*` block |
| `weld_sixteenths.beam/support` | `BeamPlateWeldsWeldD`, `SupportPlateWeldsWeldD` | for the comparison only (welds are stiff springs) |
| `k_weld`, `k_weld_rot` | - | 1e4 kip/in, 1e3 kip-in/rad per weld node |

Groups: column flange 1, column web 2, flange contact zone 3, left/right beam legs 4/5, outstanding
legs 6, beam flange 7, beam web 8, beam-side bolts 9, support-side bolts 10, contact springs 11, weld
strips 12, weld springs 20 + 4 i (+0/1/2 = global X/Y/Z, +3 rotations) for weld i in `model_info.json` `welds`.
Welds: a shell strip from the leg edge to the weld root, joined to the member line by `SPRING LINES-EDGES`;
the angles and strips use `NCOINCIDE=SELECTED` (aui `"DOMAIN"`, meshed last).

## Compare
| ADINA | RCSA |
|---|---|
| `beam_bolt_plane_shear` (2 planes per bolt) | `ConnectorBeamBoltShear` (double shear) |
| `support_bolt_shear`, `support_bolt_axial` | `BoltGroupEffectiveStrengthAtSupport` |
| `welds.<name>.F` (force on the member, global X/Y/Z), `max_kip_per_in`, `max_interior_kip_per_in`, `mean_kip_per_in` | `ConnectorBeamWeldShear` / `ConnectorSupportWeldShear` (eccentric weld group, ICR), phi Rn = 1.392 D kip/in (E70) |

Reference (DABCF, W18X35 to W14X90, 2 x LU 3x2-1/2x1/4 x 8.5 in, 3 + 3 rows 3/4" A325, V = 40 kip):
- With leg contact (default, `skill_tests/DABCFc`): beam bolts 6.3-7.2 kip per plane (max 7.18 / 17.9 =
  0.40; RCSA bolt shear 0.37); support bolts 6.6-9.4 kip shear + 1.7 / 2.7 / 4.6 kip tension
  (bottom / middle / top row), leg bearing 18.0 kip = total bolt tension (prying). RCSA group 0.43,
  critical 0.54 bolt group effective strength.
- Without contact (`contact: false`, `skill_tests/DABCFn`): beam bolts 6.4-6.8 kip per plane; support
  bolts 6.6-10.0 kip shear, +/-3.93 kip axial (top tension, bottom compression).
- Leg peaks 44-77 ksi at spiders (singular); compare forces.

Reference BCW (DABCW, RCSA joint 23 "DA BCW All bolted", same angles/bolts as DABCF, W18X35 to the W14X90 web,
V = 40 kip; property names as CAngleBCF): RCSA identical ratios to BCF (critical 0.536, support group 0.427).
ADINA (`skill_tests/DABCW`): beam bolts 6.2-7.2 kip per plane; support bolts 9.4 / 3.7 / 11.9 kip shear
(bottom / middle / top row) + 1.3 / 1.0 / 4.8 kip tension, leg bearing 14.2 kip; the flexible
web raises the peak support-bolt shear 27 % over BCF (11.9 vs 9.4 kip), partly self-equilibrating horizontal
pairs from the web dishing (see pitfalls).

Reference BG (DABG, RCSA joint 27 "DA BG All bolted", same angles/bolts, W18X35 to W24X68 girder, top cope
`Dc1` 1.09 x `Ct` 4.78 in (RCSA automatic; `cope.length` = Ct from the beam end), `"support": "girder"`,
`girder.section`, `cope.depth/length`): RCSA critical 0.536 as BCF, beam block shear 0.473 (coped). ADINA
(`skill_tests/DABG`): beam bolts 6.2-7.5 kip per plane; support bolts 10.6 / 1.7 / 12.3 kip shear + 2.0 / 0.8 /
5.1 kip tension; leg bearing 15.7 kip.

Reference welded (RCSA joints 30 "DA BCF Bolt support Weld beam" and 31 "DA BCF Weld support Bolt beam", same
angles and bolts as DABCF, W14X90 flange, V = 40 kip):
- DAWB (beam weld 1/8 in, phi Rn 2.78 kip/in): RCSA beam weld 0.529 (75.6 kip), critical 0.529. ADINA
  (`skill_tests/DAWB`): vertical per angle 15.3 (toe) + 1.8 / 2.9 (top / bottom return) = 20.0 kip; toe 1.87 kip/in
  mean, 2.10 max (0.75); bottom return end 2.66 kip/in (0.96, end node); support bolts 6.2-9.9 kip shear,
  2-10 kip tension, leg bearing 34.6 kip (stiffer welded leg pries more than DABCF).
- DAWS (support weld 3/16 in, phi Rn 4.18 kip/in): RCSA support weld 0.73 (54.8 kip). ADINA (`skill_tests/DAWS`):
  per toe weld 20.0 kip vertical, 3.9 kip pulling off the flange, 6.4 kip lateral; 3.7 kip/in mean (0.88),
  6.0 interior / 9.9 end-node kip/in at the top (the elastic weld peaks where the leg pulls away; RCSA uses the
  ICR capacity); beam bolts 6.3-7.3 kip per plane; leg bearing 8.4 kip.

## Limits
Elastic; one bolt column per leg; beam to column flange, column web (no cope) or girder (top cope); no bolt
pretension; welds are stiff springs (no weld size, no ductility); weld end nodes give local peaks.
