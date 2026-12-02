# How rcsa-to-adina works

This page explains what the skill does behind the agent conversation: where the data comes from, how the ADINA
model is built, how results are compared with RAM Connection (RCSA), and what the models do not represent.

## Architecture

```mermaid
flowchart LR
    U[User] <--> A[Agent<br/>Copilot / Claude]
    A -- execute_code --> R[RCSA MCP server]
    R <--> RC[RAM Connection<br/>model + CDF design]
    A -- params JSON --> B[build.py<br/>family builders]
    B --> F[case.in + post.plo<br/>model_info.json]
    F --> V[validate.py]
    V --> AD[ADINA 27<br/>AUI batch + solver]
    AD --> S[validation.json<br/>bolt / weld / contact forces]
    S --> C[compare.py]
    R -. rcsa.json .-> C
    C --> T[comparison.md / .csv]
```

1. **Read RCSA (agent + RCSA MCP).** The agent reads the joint (members, sections), the connection class and its
   properties (plate, bolts, welds, edge distances, copes), the design loads, and the RCSA design result: every
   check with its ratio, demand, capacity, code reference and governing load case. The checks are saved as
   `rcsa.json`.
2. **Pick the family.** The RCSA connection class selects a family builder (`scripts/families/<family>.py`).
   Families are marked **v1** (released) or **beta** (open point told to the user first); unsupported classes are
   reported, never improvised.
3. **Choose the modelling options.** The agent shows the family's options with the defaults and asks before
   building (see [Modelling options](#modelling-options)).
4. **Build.** `build.py` turns a parameters JSON (RCSA values in kip and inches, plus recorded assumptions) into a
   plain ADINA AUI command file, a post-processing batch and `model_info.json` (groups, expected values,
   assumptions). Python standard library only; no ADINA needed for this step.
5. **Run (optional).** `validate.py` runs the ADINA AUI in batch to mesh the model, checks the log for input errors
   and unmeshed surfaces, runs the solver, runs the post-processing batch and summarises the listing into
   `validation.json`.
6. **Compare.** `compare.py` lists every RCSA check and, for the checks the family maps, puts the ADINA demand on
   the same basis (per bolt, per shear plane, per inch of weld) next to the RCSA capacity.

The `.in` file is also the deliverable for the user: ADINA > File > Open Batch builds the same model.

## The model

### Geometry and members
- Plates, flanges and webs are **shells on their mid-surfaces** (4-node, 6-DOF), meshed finer (0.5 in) in the
  connection region and coarser away from it.
- Members are **short stubs**: the supporting column or girder is fixed at both ends; the supported beam is loaded
  at its tip with the RCSA force and a flange couple, so that the moment is zero where RCSA assumes it (for
  example at the bolt line of a single plate) and the connection sees the RCSA design basis.
- Columns are always along global Z. Geometry comes from the RCSA section database (or a `sections` table).

### Bolts
| Use | Model |
|---|---|
| Bolts mainly in shear (shear tabs, angles, tees, seats, splices, gussets) | a beam element per shear plane (solid round, bolt diameter), tied to each ply by a washer-size rigid-link "spider" (radius d/2 + 0.175 in) |
| Bolts mainly in tension (end plates) | tension-only axial spring k = E A_t / grip, plus in-plane shear springs |

Bolts are snug-tight and fit their holes: no pretension, slip or clearance unless an option adds them
(`pretension` on the moment end plate shifts the bolt springs so they carry Tb at zero gap).

### Welds
| Model | Where | Output |
|---|---|---|
| Rigid (shared nodes) | default where weld forces are not needed | none (full-strength joint) |
| Springs on separate weld-root nodes | welded angles, tees, end plates, seats, gusset edges, fully welded splice; `weld_model: springs` on the single plate, shear end plate, moment end plate, flange plate, base plate and direct weld | weld force per inch along each weld (mean, interior peak, end-node peak), forces by direction |

Weld size is not modelled (springs are stiff); it is used to compute the comparison capacity
phi Rn = 1.392 D kip/in (E70, D in sixteenths).

### Contact
Compression-only area springs between plates that bear on each other (end plate on the column flange, angle legs
and tee flanges on the support, beam on the seat). They capture prying and bearing; they carry no tension.

### Loads and solution
Line loads at the stub tips, applied in steps when the model is nonlinear (contact, tension-only bolts,
optional nonlinear levels). The default material is linear-elastic steel (E = 29,000 ksi, nu = 0.3).

## Modelling options

| Option | Values | Status |
|---|---|---|
| Weld model | `rigid` / `springs` | springs in the welded variants of all v1 shear families; `weld_model` on single plate, shear end plate, moment end plate, flange plate, base plate, direct weld (one spring weld per model) |
| Bolt pretension | `false` / `true` (Tb from AISC J3.1) | moment end plate |
| Bolt model | `rigid` / `bearing` (nonlinear per-bolt bearing springs, AISC load–deformation curve) | single plate, moment end plate |
| Bolt holes | `false` / `true` (standard hole in a mapped ring; the bolt reaches only the hole edge) | single plate |
| Material | `elastic` / `plastic` (bilinear steel, plastic strain against a 5 % limit) | single plate |

The family reference lists the options a family supports; the agent asks before building and records the choice
in the report. Defaults reproduce the verified elastic model.

What the agent asks, per family (a dash means no question; the default model is used):

| Family | Weld model | Bolt pretension | Bolt model / holes / material |
|---|---|---|---|
| Single plate | asked | - | asked |
| Shear end plate | asked (beam weld; not with a welded support side) | - | - |
| Moment end plate | asked | asked | bolt model asked |
| Flange plate | asked | - | - |
| Base plate | asked | - | - |
| Direct weld (beta) | asked | - | - |
| Clip angle, tee, seat | welded sides are always springs (weld forces need them) | - | - |

Only one spring-weld interface per model; most connections have one weld, so this covers them.

## Results and how to read them
- **Forces, not peak stresses.** Compare bolt shear and tension, weld force per inch, contact and reaction totals
  with RCSA. Point stresses at bolt spiders, weld ends and plate corners are singular and are never design values.
- **Equilibrium is checked.** Reaction sums must equal the applied load; weld and bolt totals must add up.
- **Elastic vs RCSA's ductile methods.** RCSA's eccentric bolt and weld group capacities (instantaneous center
  method) rely on ductility; an elastic model shows higher peaks at the most loaded bolt or weld end. The
  difference is expected and is explained in the report.
- Reference values for every family (ADINA vs RCSA) are in the family references under
  [`references/`](../.github/skills/rcsa-to-adina/references/families.md).

## Quality
- Every family was built and solved in ADINA 27 and compared with RCSA on at least one reference joint; equilibrium
  and the comparison are recorded in its reference.
- `scripts/regress.py` rebuilds every example and checks the generated `.in` files against recorded hashes, so a
  change in one place cannot silently alter another family.
- [`references/pitfalls.md`](../.github/skills/rcsa-to-adina/references/pitfalls.md) records every modelling error
  found during development (each cost a failed or wrong run) and the rule that prevents it.
- Families move from beta to v1 when their open point is closed and a second reference case agrees with RCSA.

## Limitations
- Shell models on mid-surfaces: plate thickness offsets, weld geometry and through-thickness effects are not
  represented; 3-D solid models are out of scope.
- Default models are linear-elastic: limit states that need yielding, fracture or large deformation (net-section
  rupture, block shear, bearing and tear-out capacity) stay with RCSA's checks unless the nonlinear options are
  used, and even then the model gives an indication, not a code capacity.
- No bolt pretension, slip or hole clearance in the default model (pretension: moment end plate option); welds have no size-dependent stiffness or
  ductility.
- The models verify how forces are distributed for one load case (the governing RCSA case). They do not replace
  the RCSA design.
