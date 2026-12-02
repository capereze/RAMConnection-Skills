# Family: four-angle shear beam splice, all bolted (`Bentley.AISC.BS4AnglesBS`)

> **Beta:** one reference case; less common connection, needs a second reference before release.

Module: `scripts/families/angle_splice.py`. Example: `examples/angle_splice_BS4A.json`.
Implemented: template "DA BS All bolted": a pair of angles on each beam end (beam legs on both sides of the
web, one bolt column), outstanding legs of the two pairs bolted back to back (one bolt line per leg), same
section both sides, shear V2 only. Welded legs, several bolt columns: planned.

## Read from RCSA (rcsa-mcp)
Joint type `BEAM_SPLICE` (forces on `right_member`, RCSA Loads `V2`).
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("LeftCAngleAngle", "Setback", "DistTopEdge", "LbeamPlateBoltsBolt",
     "LbeamPlateBoltsSpaV", "LBeamSidePlateLev", "LBeamSidePlateLeh", "SupsideplateBoltsBolt",
     "SupSideplateBoltsSpaV", "SupSidePlateLev", "SupSidePlateLeh")}
n = {k: c.get_property(k, 0) for k in ("LBeamPlateBoltsNrow", "LBeamPlateBoltsNcol", "SupSideplateBoltsNrow",
     "SupSideplateBoltsNcol", "PosC")}
short_on_beam = c.get_property("ShortSideOnBeam", True)
```
`SymmetricalAngles` = true uses `LeftCAngleAngle` on both sides (`RightCAngleAngle` is then ignored).

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `angle.section`, `angle.length` | `LeftCAngleAngle`; length not exposed | default max over sides of (n - 1) s + 2 Lev |
| `angle.short_leg_on_beam`, `angle.dtop` | `ShortSideOnBeam`, `DistTopEdge` | dtop only when `PosC` = TopLocated |
| `bolts_beam.n/pitch/lev/leh/dia` | `LBeamPlateBoltsNrow`, `LbeamPlateBoltsSpaV`, `LBeamSidePlateLev/Leh`, `LbeamPlateBoltsBolt` | Leh = angle toe to bolt |
| `bolts_out.*` | `SupSideplateBolts*`, `SupSidePlateLev/Leh`, `SupsideplateBoltsBolt` | bolt at toe - Leh on each outstanding leg; `SpaH` ignored |
| `setback` | `Setback` | gap between beam ends (0.25 in min half gap in the model) |
| `load.V` | `V2` | |

Model: both sides (the joint is antisymmetric, not symmetric), stubs 24 in, left end fixed, right end V plus a
flange couple so that M = 0 at the splice line; leg-to-leg compression-only contact (default on). Groups:
left angles 1/2, left outstanding legs 3, left web/flanges 4/5, right 6-10, bolts beam left/right 11/12,
outstanding-leg bolts 13, contact 14.

## Compare
| ADINA | RCSA |
|---|---|
| `beam_bolt_plane_shear_left/right` (2 planes per bolt) | `ConnectorBeamBoltShear`, `BoltGroupEffectiveStrength` |
| `out_bolt_shear` (single shear, 2 per row) | `BoltGroupEffectiveStrengthAtSupport` (eccentric group) |

Reference (BS4A, RCSA joint 21, W18X35, 4 x L3X3X3/16 x 9.5 in, 3 + 3 rows 3/4" A325-N, V = 40 kip): RCSA bolt
group at support 0.657 (60.8 kip eccentric-group strength for 6 single-shear bolts = 3.4 phi rn), beam bolt group
0.506, angle shear rupture 0.593, bolt shear 0.372 (uniform). ADINA (`skill_tests/BS4A`): Z reaction 40.0; left
and right identical; beam bolts 8.2 (outer) / 5.7 (middle) kip per plane (0.46 of phi rn 17.9: the V x 1.25 in
moment about the beam bolt line); outstanding-leg bolts 6.8-7.6 kip (0.42), no axial and no leg contact
(antisymmetry). Peaks 36-43 ksi at spiders.

## Limits
Elastic; one bolt column per leg; no bolt pretension or hole clearance.
