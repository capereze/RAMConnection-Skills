# Family: corner gusset (`Bentley.AISC.GPlateCBB`)

> **Beta:** the FE interface forces differ from the UFM distribution by design (stiffness-based vs assumed
> equilibrium); read them as a check of the UFM assumptions, not as a pass/fail. Column axial force and a
> bolted beam interface are not modelled yet.

Module: `scripts/families/gusset.py`. Examples: `examples/gusset_GPCBB.json` (HSS, welded),
`gusset_GPCBB2L.json` (2L bolted), `gusset_GPCBBCA.json` (HSS, clip angles to the column),
`gusset_GPCBBSP.json` (HSS, single plate to the column).
Implemented: one upper-right brace, beam to column flange, brace force only, elastic.
- Brace: HSS slotted and welded (`URBrace_DC_EndConnectionType` = Slotted, `URBrace_DC_Welded` = Welded) or
  double angle bolted (`URBrace_DoubleSection` = true, `URBrace_DC_Welded` = Bolted, one bolt line).
- Gusset to beam: directly welded (`URBeamCnx_ClipType` = 3).
- Gusset to column: directly welded (`URColCnx_ClipType` = 3), clip angles bolted to the column and welded to
  the gusset (`URColCnx_ClipType` = 2, `URColCnx_CA_WeldedToSupport` = Bolted, `URColCnx_CA_WeldedToBeam` = Welded)
  or a single plate welded to the column and bolted to the gusset (`URColCnx_ClipType` = 1).
Planned: bolted beam interface, column axial force, other quadrants and joints (CVR, VXB, BP, CCB), gusset
buckling. RCSA has no end-plate gusset-to-column option (`URColCnx_ClipType`: None, SinglePlate, ClipAngles,
DirectlyWelded).

## Read from RCSA (rcsa-mcp)
Joint type `COLUMN_BEAM_BRACES`: `joint.right_beam = Member(...)`, `joint.upper_right_brace = Brace(section,
material, length, angle)` with `Forces(axial=...)` on the brace. Assign `CBB_DW`, then set the interface types:
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
for k, v in (("URColCnx_ClipType", 3), ("URBeamCnx_ClipType", 3), ("URBrace_DC_EndConnectionType", 1),
             ("URBrace_DC_Welded", 2)):
    c.set_property(k, v)
s = {k: c.get_property(k, "") for k in ("URBrace_Section", "URBrace_GussetPlate_t", "URBrace_GussetPlate_HorLength",
     "URBrace_GussetPlate_VerLength", "URBrace_DC_Toe_L", "URBrace_DC_s", "URBrace_WP_x", "URBrace_WP_y",
     "URColCnx_CA_Angle", "URColCnx_CA_Gage", "URColCnx_CA_SP_bolts_spaV", "URColCnx_CA_SP_L")}
angle = c.get_property("URBrace_SlopeAngle", 0.0)
nrow = c.get_property("URColCnx_CA_SP_bolts_nrow", 0)
```
RCSA does not list Hb, Vb, Hc, Vc directly: Vb = beam-to-column connection shear (`ConnectorBeamShear*`
solicitation), Hb = its axial (`ConnectorBeamAxialBlockShear`, `ConnectorBeamTensile*`), Vc = P sin - Vb,
Hc = P cos - Hb. With clip angles, `ConnectorSupportBoltShear` = Vc and `ConnectorBoltTensionPryingAction` = Hc
confirm this labelling.

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `brace.section/angle/wp` | `URBrace_Section`, `URBrace_SlopeAngle`, `URBrace_WP_x/y` | angle from the horizontal; WP at the beam/column centrelines |
| `gusset.t/LH/LV` | `URBrace_GussetPlate_t/HorLength/VerLength` | weld lengths on beam / column |
| `weld.Lw`, `weld.dp` | `URBrace_DC_Toe_L` (= Heel), `URBrace_DC_s` | HSS: slot weld length, plate end beyond the welds |
| `brace.type` = `double_angle`, `brace.long_leg_on_gusset`, `brace.gage` | `URBrace_DoubleSection`, `URBrace_LSOG` | 2L: gage default leg - `bolts.lev` |
| `bolts.n/pitch/dia/lev/leh_gusset/leh_angle` | `URBrace_DC_Bolts_ncol/spaH/bolt`, `URBrace_DC_Lev/Leh` | 2L: one bolt line on the brace axis |
| `column_connection` | `URColCnx_*` | `{"type": "welded"}` (default), `{"type": "clip_angles", "section", "length", "nrow", "pitch", "gage", "dia", "y_center"}` or `{"type": "single_plate", "t", "nrow", "pitch", "lev", "leh", "a", "dia", "gap", "y_center"}` (`URColCnx_SP_tp`, `_BP_bolts_nrow/spaV`, `_BP_Lev/Leh`, `_SP_a`; gap = gusset to column face, `URBrace_GussetPlate_sC`) |
| `setback` | `Setback` | beam flange start; the beam web is welded to the column flange |
| `frame.R`, `frame.Ab` | right beam `V2`, `Axial` (Loads table) | beam end reaction (down) and axial (tension +) at the beam stub end, with a tip couple so M = 0 at the column face |
| `gusset_fy` | `URBrace_GussetPlate_Material` Fy | elastic-plastic gusset (bilinear, ET = E/100), 20 load steps |
| `load.P` | `Brace1Axial` | tension positive |

## Model
- Gusset polygon: beam weld O1-A, column edge O2-C, chamfer perpendicular to the brace through the plate end
  (as far out as LH/LV allow). Panels: a strip along the brace (stations = brace connection stations plus the
  outline corners and clip-angle ends projected across the brace), side quads to the outline (projections
  snapped to outline vertices within 1 in), and a corner region built around an interior point K on the brace
  axis near the corner; all edges get an EVEN number of divisions (4-node free-form meshing). Long thin
  triangles fail to mesh and leave holes (validate.py fails on that warning).
- Welds = stiff springs (1e4 kip/in per node, X/Y/Z) between coincident gusset and flange lines
  (`SPRING LINES-EDGES`, gusset meshed last with `NCOINCIDE=GROUP`): the interface forces are the spring sums.
- HSS not modelled: P as uniform loads on the slot weld lines. Double angle: attached legs on both gusset faces,
  outstanding legs on the heel line, 2 bolt elements per bolt, angles extended 12 in and loaded at their ends.
- Clip angles: the two outstanding legs = one plate against the column flange (heel line at the gusset edge),
  the legs on the gusset are represented by the gusset itself; gusset edge -> heel line by X/Y/Z springs plus a
  rotational spring (gusset bending = heel rotation); bolts to the column flange with spiders, compression-only
  contact plate -> flange; 10 load steps.
- Single plate: plate on the -z face of the gusset, welded to the column flange (plate edge on the flange
  mid-surface), one bolt line at x = a in single shear (plate -> gusset); gusset edge free at x = gap; the column
  interface forces are the bolt shear sums (`interface_on_column.source` = plate bolts).
- Groups: column 1/2/3 (contact zone), beam flanges 6, web 7, clip plate 15, single plate 16, gusset 20, springs 21-23 (beam
  X/V/Z), 24-26 (column X/V/Z), 27 (clip rotation), 28 (gusset drilling, 1e3 kip-in/rad per weld node), angles
  30/31, brace bolts 32, column bolts 33, contact 34.
- Gusset shells: 6-DOF (spiders need them) with drilling springs along the welds (else singular pivots);
  STANDARD 5-DOF when `gusset_fy` is set and nothing is spidered to the gusset (HSS brace, welded or clip
  angles): the 6-DOF gusset diverged as soon as the weld ends yielded.

## Compare
| ADINA | RCSA |
|---|---|
| `interface_on_beam.H/V` | Hb, Vb |
| `interface_on_column.H/V` | Hc, Vc |
| `interface_on_beam.M`, `interface_on_column.M` (kip-in about the weld-line centre, CCW positive with the column on the left; `e_V`, `e_H` = resultant offset) | UFM interface moments (zero when alpha = alpha_bar, beta = beta_bar; RCSA `MomentProvidedBy`) |
| `bolt_plane_shear` (2L) | `ConnectorBeamBoltShear` (RCSA uses one shear plane per bolt) |
| `col_bolt_axial` (< 0 = tension), `col_bolt_shear_v`, `col_contact_total` | `ConnectorBoltTensionPryingAction`, `ConnectorSupportBoltShear` |
| gusset peak vs `expected.whitmore_stress` | `BraceWhitmoreYielding` |

Results (W18X35 / W14X90, P = 100 kip at 45 deg, PL 3/4 A36; joints of `SP_BCW_BG_verification.rcnx`):

| Case (RCSA joint) | ADINA Hb / Vb / Hc / Vc | RCSA Hb / Vb / Hc / Vc |
|---|---|---|
| GPCBB (12): HSS 4x4x1/4 welded, gusset welded both edges | 36.3 / 40.0 / 34.4 / 30.8 | 39.5 / 39.4 / 31.2 / 31.3 |
| GPCBB2L (13): 2L 4x4x3/8, 6 bolts, welded both edges | 39.9 / 42.9 / 30.8 / 27.9 | 43.4 / 34.5 / 27.3 / 36.2 |
| GPCBBCA (14): HSS welded, clip angles L4x4x1/2 to column | 48.5 / 45.9 / 22.2 / 24.8 | 41.6 / 36.8 / 29.1 / 33.9 |
| GPCBBSP (15): HSS welded, single plate 1/4, 3 bolts to column | 48.2 / 56.7 / 22.5 / 14.0 | 42.2 / 36.0 / 28.5 / 34.7 |

- Mesh check (GPCBB with 0.5 in): 36.4 / 39.9 / 34.3 / 30.8: converged.
- Interface moments (beam / column, kip-in): GPCBB 4.5 / -24.5; GPCBB2L 24.4 / 36.6; GPCBBCA -206 / -17;
  GPCBBSP -369 / - (beam resultant 6.5 in towards the column). Gusset moment equilibrium about the work point
  closes to 0.1 kip-in (GPCBB).
- Frame forces (GPCBBF, RCSA joint 16: GPCBB + beam V2 = 40, Axial = 20 kip): ADINA beam edge H = 35.5,
  V = 54.9, M = -46; column edge H = 35.2, V = 15.8, M = -149 kip(-in). The beam end shear changes the
  gusset split (beam deflection), whereas the UFM interface forces in RCSA are unchanged (only the
  beam-to-column connection takes R and Ab: axial 59.5 = Hb + Ab).
- Elastic-plastic (GPCBBP, P = 300 kip, Fy = 36): gusset peak 36.0 ksi, plastic strain 8e-6 (local at the weld
  ends), interface forces 3.0 x the 100 kip values: the gusset stays essentially elastic up to the Whitmore
  nominal (15.3 x 0.75 x 36 = 413 kip).
- 2L bolts per plane (corner -> gusset end): 8.5, 6.8, 6.9, 7.6, 9.4, 13.0 kip: the bolt nearest the
  gusset end (where the angles leave) takes the most; max 13.0 / 17.9 = 0.73 per plane.
- Clip angles: column bolt tension 4.7-7.3 kip (34.5 total, prying) with 13.5 kip contact; bolt vertical shear
  24.8 kip. The bolted clip angles are much softer than the welded beam edge, so the FE model sends more of
  the brace force to the beam than the UFM (RCSA) split.
- Single plate: plate bolts (bottom -> top) 6.6 / 7.9 / 15.7 kip resultant (the plate eccentricity loads the top
  bolt); RCSA: plate bolt group 1.35 (NO GOOD) for 44.9 kip. The 1/4 in plate with 3 bolts is far softer than the
  welded beam edge, so the FE column share (26 kip) is about half of the UFM share (44.9 kip).
- Gusset peaks: 12-36 ksi (HSS), at the bolt spiders for 2L; nominal Whitmore stress 8.7 ksi (HSS).

## Limits
Elastic unless `gusset_fy` (gusset only; members elastic); HSS and its shear lag not modelled; beam-to-column
connection = web welded to the column flange (RCSA single plate); clip-angle legs on the gusset not modelled
separately; no column axial force; small displacements (no gusset buckling).
