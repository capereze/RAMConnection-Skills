# Pitfalls (each one caused a failed or wrong run)

## Geometry and meshing
- Column along global Z (users expect it vertical in ADINA). Build local, rotate when writing.
- Use short stubs (about 2 d) loaded to reproduce the RCSA design basis (e.g. inflection point at the
  single-plate bolt line). A long simply supported beam put ~730 kip-in on the single-plate bolts.
- One GSURFACE per surface; big lists fail silently with "Insufficient memory".
- Plates that must share nodes (welds) need identical points along the shared edge; split surfaces at
  every bolt row / plate edge on both parts.
- HEADING under 80 characters (longer text breaks the batch log).
- Paths with spaces are rejected by the AUI.

## Springs and contact
- 2-node springs between NON-coincident nodes act along the line joining the nodes, not along the
  stated DOF, with elongation positive. This is fine when the joining line IS the DOF direction (end plate
  to column flange along x, bolts plate -> flange). Springs meant to act across that line (e.g. lateral
  springs across a gap) must connect coincident (but separate) nodes: give the second face its own
  points (`tag`) and mesh solids with `NCOINCIDE=GROUP`.
- Relative displacement for coincident nodes = node2 - node1 (set2 - set1) along the DOF. Choose the
  order so compression is negative, or the "compression-only" springs become tension-only and the
  plate sinks freely.
- Contact springs need near-zero tension stiffness (1e-5); 0.1 % let a separating zone carry 24 kip.
- `SPRING POINTS` at a point that no element meshes does not get a proper node: the springs behaved as
  grounded (reactions 26 of 40 kip). Generate the node first with `GPOINT NCOINCIDE=NO` (aui `gpoints`).
- Linear spring groups have no ELASTIC_FORCE output; use nonlinear springs where forces are needed.
- Interface forces along a weld: `SPRING LINES-EDGES` between two coincident lines (second set of points with
  `tag`, that group meshed LAST with `NCOINCIDE=GROUP`). Both lines need the same NDIV and orientation, and
  no adjacent surface may re-subdivide them (`SUBDIVIDE SURFACE` overrides `SUBDIVIDE LINE`): a coarse
  column web on the flange/web junction line gave 14 springs instead of 26 and wrong sums.
- Triangular surfaces: repeat the last point (`P4 = P3`).
- `NCOINCIDE=GROUP` keeps a multi-thickness part (flange + web groups) from sharing its own junction nodes: use
  `NCOINCIDE=SELECTED NCDOMAIN=n` with a `DOMAIN` of that part's surfaces (aui `ncoincide="DOMAIN"`). DOMAIN
  rows need quoted types (`'SURFACE' 12`): an unquoted `SURFACE` row ends the table after the first row.
- DOMAIN groups are meshed after all other groups (aui does it): a later `NCOINCIDE=ALL` group would merge its
  nodes onto the separate weld-root nodes and the weld springs would connect a node to itself.
- Fillet welds between non-coplanar plates (angle leg to web/flange): a shell strip from the leg edge to a
  second (tagged) root line coincident with the member line, then `SPRING LINES-EDGES` root -> member in X/Y/Z
  plus soft rotational springs (the strip root nodes are 6-DOF). Report kip/in with the end nodes separately.
- A weld root line on the edge of the fine mesh zone gets the coarse NDIV of the neighbouring surface (coarse
  `SUBDIVIDE SURFACE` overrides the line): the springs pair mismatched nodes and the weld length comes out short.
  Keep both sides of every weld line fine (welded seat top toe: extend the fine zone 1 in above).
- Rigid links (spiders) require 6-DOF shells ("Rigid links cannot be used with SHELL having 5 DOFs").
- 6-DOF shell nodes reached only by translational springs keep an almost free drilling rotation (A5 warning,
  "nonpositive pivot"): add rotational springs on that DOF. A 6-DOF gusset with plasticity diverged once the
  weld ends yielded; STANDARD shells converged.
- `run_aui` on post.plo can leave an old post.pls: validate.py now deletes post.pls/plg before post-processing.
- 4-node FREE-FORM meshing fails ("Please, modify mesh density for surf n") when a surface has an odd total
  of boundary divisions or is a long thin triangle; the surface is then left UNMESHED and the run still
  "succeeds" with wrong results. Give every edge an even NDIV, avoid slivers, and treat that warning as an
  error (check `_check.ilg`). `NODES=3` is rejected for SHELL groups (6-DOF and STANDARD alike).
  The parity depends on the section: a column web cell next to a weld line (explicit NDIV 4), with a coarse
  web row above or below it, meshed on W14X90 but was left unmeshed on W16X89 (a visible hole in the web).
  When a member face carries a weld line, mesh that member structured: mapped surfaces with explicit even
  divisions shared by neighbours, the weld-row divisions equal to the weld line NDIV (single plate `web_fine`;
  checked on seven column sections). Making the whole web fine free-form also meshes, but gives irregular
  transitions (supports `conn_web` still does this). A generated `.in` that was not run through validate.py is
  not checked for this.
- Interface lines must also be edges of the neighbouring member surfaces (split the flange grid at every
  interface station); a spring line that is not part of any element leaves floating nodes and the reaction
  sums no longer match the loads.

## Elements
- 6-DOF shells attached to 3-D solids leave the drilling rotation free: use STANDARD shells there.
- Rigid-link spiders: the master must not be a node of the slave group (offset 0.05 in); `NEARBY`
  ignores interior solid nodes unless `BOUNDARY=NO`.
- `NEARBY` spiders grab every node of the slave group within the radius, also on other plies: two plies
  closer than the radius (double-angle beam legs, 2 zl = tw + ta) must be in separate groups.
- `SPRING ELFACESETS` pairs each set1 node with the closest set2 node: set1 must contain only the
  bearing face (e.g. the outstanding legs, not the whole angle) and both faces need the same mapped grid.
- Bolts as single nodes give singular 80-100 ksi peaks; use washer spiders.
- Short bolt beams between two spidered plies are bending-stiff: when a thin support (column web) dishes under
  bolt tension they pick up large self-equilibrating shear pairs. Report the in-plane components that carry the
  load (sum = V) next to the resultants.
- Anchors/rods in compression push heads into concrete: make them tension-only.

## Solution and post-processing
- `adinas -b` detaches; wait on the .msg file (validate.py does).
- Re-run the .in after every change: the .dat in the folder must be the one built from the current .in.
- ADINA convergence is energy-based by default; check equilibrium and the .out pivots
  ("nonpositive pivots", "ratio of diagonals") before trusting results.
- Plate peaks at weld ends, plate corners and spiders are singular; compare forces, not peaks.
