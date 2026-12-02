# Building blocks (all verified with ADINA 27.00)

Units kip-in-ksi. Geometry in a local frame, written rotated so the column is along global Z
(`AuiModel.to_global`, default X = x, Y = -z, Z = y). Load directions `idirn` 11/12/13 are GLOBAL X/Y/Z.

| Block | Purpose | `aui.py` | Verified in |
|---|---|---|---|
| B1 Member stubs | W/HSS/L/WT as mid-surface shells; stub length so the load reproduces the RCSA design basis | `surf`, `rect`, `shell_group` | SPJ1, MEPJ1 |
| B2 Plates | plates, stiffeners, gussets; mapped mesh; bolt points as grid vertices | `surf`, `rect` | all |
| B3 Welds | shared nodes along the weld line (plate edge on the member mid-surface) | point reuse | SPJ1, MEPJ1 |
| B4 Bolts in shear | 1 BEAM element per bolt (solid round) + washer spiders at both ends | `bolt_beams`, `spider` | SPJ1 |
| B5 Bolts in tension | tension-only axial spring plate->support (+ linear shear springs) | `nonlinear_k`, `propertyset`, `spring_points` | MEPJ1 |
| B6 Contact | compression-only area springs between two coincident face sets | `elfaceset_group`, `spring_elfacesets` | MEPJ1, BasePlateJ4Solid |
| B7 Concrete support | grounded area springs (bearing, optional cap) + tension-only anchors | `spring_elfacesets` (set2 = 0), `spring_points` (p2 = 0) | BasePlateJ1, BasePlateJ4 |
| B8 Loads | line loads at the stub end: web shear + flange couple; ramp for nonlinear springs | `line_loads`, `ramp` | all |
| B9 Post | `.plo` listing + `summarize()` parser in the family module | family `plo`/`summarize` | all |

## Command forms that work (raw lines)
- `SUBDIVIDE LINE NAME=n MODE=DIVISIONS NDIV=k` (the table form is rejected).
- `SUBDIVIDE SURFACE NAME=n MODE=DIVISIONS NDIV1=a NDIV2=b` (aui `surf(..., size=(a, b), mapped=True)`;
  octagonal hole rings, single plate `holes`).
- `GPOINT NCOINCIDE=NO` + `ENTRIES point`: own node at a point coincident with an element end (aui `gpoints`;
  partner of 2-node springs, single plate `bolt_model: bearing`).
- `ELFACESET NAME=n OPTION=GROUP GROUP=g`.
- `GSURFACE ... MESHING=FREE-FORM` with ONE surface per command.
- `RIGIDLINK NAME=n SLAVETYPE=NEARBY MASTERTYPE=POINT MASTERNAME=p DISTANCE=r GROUP=g [BOUNDARY=NO]`.
- `CROSS-SECTION PIPE NAME=n DIAMETER=d SOLID=YES`; `EGROUP BEAM ... RESULTS=FORCES`; `GLINE ... XO YO ZO`.
- `PROPERTY NONLINEAR-K` rows `relative-displacement force`; `PROPERTYSET ... NONLINEAR=YES NK=k [PTYPE=AREA]`.
- `SPRING POINTS` columns `name P1 DOF1 P2 DOF2 PSET` (2-node) or `name P1 DOF1 P2 PSET` with P2 = 0.
- `SPRING ELFACESETS` columns `name set1 dof1 set2 dof2 pset` (2-set) or `name set1 dof1 set2 pset` (set2 = 0).
- Partial fixity: `FIXITY NAME=LATERAL` / `Y-TRANSLATION` / `DATAEND`, then `fix_lines(lines, "LATERAL")`.
- Weld interface forces (B10): `SPRING LINES-EDGES GROUP=g` rows `name line1 dof1 line2 dof2 pset` between a tagged
  (gusset) line and the coincident flange line; `shell_group(..., ncoincide="GROUP")`; `spring_lines` (GPCBB).
  `ZONELIST ... VARIABLES=ELASTIC_FORCE X-COORDINATE Z-COORDINATE` lists each spring with its position
  (interface moments).
- Connector bearing on a column flange: `clip_angle._support_column_flange(..., zones, ...)` makes the
  flange under each z-station zone a mapped contact group (3) on the connector grid (B6).

## Block parameters
- **Bolt spider radius**: d/2 + 0.175 in (washer); master point 0.05 in off the ply plane.
- **Bolt beam orientation vector**: any global vector not parallel to the bolt axis; NODAL_FORCE-S/T are
  shears in that frame (single plate: vector = global Z, so S = vertical shear).
- **Tension-only bolt**: k = E At / grip; compression branch 1e-3 k (or 1e-4 k for unbonded anchors).
- **Contact / bearing**: compression stiffness per area (steel-steel 10,000 kip/in^3; grout-concrete
  150 kip/in^3), tension branch <= 1e-5 of it.
- **Loads**: web shear V/(d - tf) per length on the web end line; flange couple
  M/(d - tf)/bf per length on each flange end line (opposite signs); axial by area.
