# Family: single plate (`Bentley.AISC.SPlateBCF`, `SPlateBCW`, `SPlateBG`)

Module: `scripts/families/single_plate.py`. Examples: `examples/single_plate_SPJ1.json` (BCF),
`single_plate_BCW.json`, `single_plate_BG.json`.

`support`: `column_flange` (BCF), `column_web` (BCW; beam must fit between the column flanges),
`girder` (BG; beam top flush with the girder top, top cope required: `cope.depth` = `Dc1`,
`cope.length` = `Ct`, both from RCSA).

## Read from RCSA (rcsa-mcp)
```python
j = model.get_joint(JOINT_ID)
ac = model.connections_for(j)[0]            # class_name must be Bentley.AISC.SPlateBCF
c = ac.connection()
props = {k: c.get_property(k, "") for k in ("plateTp", "PlateMaterial", "Bolt", "SpaV", "Lev", "Leh",
                                            "A", "Setback", "DistTopPlateEdge", "Weld")}
props.update({k: c.get_property(k, 0) for k in ("Nrow", "Ncol", "WeldD", "PosC")})
loads = c.get_table("Loads")                # V2 of the design load condition
dr = c.design()                             # critical ratio and capacities for the comparison
```
Typed properties need a default of the same type (`get_property("Nrow", 0)`).

## Parameters (kip, in)
| JSON | RCSA property | Notes |
|---|---|---|
| `beam.section`, `column.section` | joint members | exact RCSA names, e.g. "W 18X35" |
| `plate.t` | `plateTp` | |
| `plate.dtop` | `DistTopPlateEdge` | only when `PosC` = TopLocated (0); omit for centred |
| `bolts.n` | `Nrow` | `Ncol` must be 1 (two columns not implemented) |
| `bolts.pitch`, `bolts.lev`, `bolts.leh`, `bolts.a` | `SpaV`, `Lev`, `Leh`, `A` | |
| `bolts.dia` | from `Bolt` name (e.g. 3/4" A325 -> 0.75) | |
| `setback` | `Setback` | 0 in RCSA -> 0.5 in used (mesh gap) |
| `cope.depth`, `cope.length` | `Dc1`, `Ct` | girder support only |
| `load.V` | `Loads` V2 of the design condition | positive down |
| `basis` | - | `bolts` (default, RCSA: V at bolts, V a at weld), `weld`, `tip` |
| `weld_model` | - | `rigid` (default, shared nodes) or `springs` (weld force per inch; `k_weld`, `k_weld_rot` = 1e5) |
| `weld.D16` | weld size (1/16 in) | comparison only: phi Rn = 2 x 1.392 D kip/in (fillets both sides) |

## Optional modelling levels (independent; defaults reproduce the verified elastic model)
Ask the user which to use before building (SKILL.md step 3). All three nonlinear levels together approximate the CBFEM
approach (IDEA StatiCa: plastic plates, per-bolt bearing/tearout, 5 % strain limit).

| JSON | Values | Effect |
|---|---|---|
| `bolt_model` | `rigid` (default), `bearing` | `bearing`: nonlinear springs per bolt in X and Z between the plate spider and the bolt end, AISC IC curve R = Rult (1 - e^(-10 D))^0.55; Rult per direction = nominal min(Fnv Ab, plate and web 2.4 d t Fu / 1.2 lc t Fu), lc towards the edge or next hole the bolt bears on (bottom bolt down: plate edge; top bolt down: beam web above / cope). Axial and rotations tied (`k_tie`). Bolt grade from `bolts.grade` (A325-N/X, A490-N/X) or `bolts.Fnv`; Fu from `plate.material` / `beam.material` or `Fu`. |
| `holes` | `false` (default), `true` | octagonal standard hole d + 1/16 (`bolts.hole` overrides) in a mapped ring around each bolt; the plate spider reaches only the hole-edge nodes. The ring half-size is a multiple of `mesh_fine` that fits within s/2, lev, leh and a; if there is no room the build stops and gives the `mesh_fine` to use. Same rings in the beam web (clear of the beam end, flanges and cope corner). |
| `material` | `elastic` (default), `plastic` | bilinear plate / beam / support (Fy from `material`, `Fy` overrides; Et = E/100), bolts elastic. Report `ACCUM_EFF_PLASTIC_STRAIN` peaks against `strain_limit` (0.05). |
| `weld_model` | `rigid` (default), `springs` | `springs`: weld force per inch, throat stresses (with `weld.D16`) and the profile along the weld; `rigid` gives no weld forces. |
| `steps`, `max_factor` | 10, 1.0 | load ramp used when `bearing` or `plastic` is on; set `max_factor` > 1 to push past the design load (results are at the last step). |

Extra results: `bearing_x` / `bearing_z` / `bearing_resultant` per bolt (bottom first; = bolt shears) and
`model_info.json` `bearing_capacity` (Rult per bolt: down / up / out / in); plastic strain peaks per group.

## Compare
| ADINA (`validation.json` results) | RCSA |
|---|---|
| `bolt_shear_vertical` per bolt (sum = V) | V / n (uniform), ratio Bolt shear |
| `bolt_shear_horizontal` (~0 for `basis=bolts`) | 0 at the inflection point |
| `Z-REACTION_SUM` | V |
| `welds.plate_to_support` (`weld_model: springs`): F, kip/in mean / interior / max | plate-to-support weld check |
| same, with `weld.D16`: `throat` (2 x 0.707 w), `mean/max_interior/max_stress_ksi`; `profile` = [position, fX, fY, fZ, f] kip/in per node along the weld (global; X = normal to the support face, Z = along the weld) | demand only: ADINA computes no weld capacity |

Reference (SPJ1, W18X35 to W14X90, 4 x 3/4", V = 40 kip): 8.26 / 11.74 / 11.74 / 8.26 kip; max ratio
11.74 / 17.9 = 0.65 vs RCSA 0.61 (critical: block shear 0.74). Plate peak 77 ksi (weld-end corner),
beam web 38 ksi, column flange 8 ksi.

Weld springs (SPJ1W = SPJ1 with `weld_model: springs`, `skill_tests/SPJ1W`): bolts unchanged (8.26 / 11.74 /
11.74 / 8.26 kip); weld 40.0 kip vertical over 12 in, 4.26 kip/in mean (0.51 of 8.35 for 3/16 both sides),
7.5 kip/in interior peak (0.90, shear + V a bending), 18.2 at the end nodes. The column web shares the weld
line, so it is meshed fine over the plate length in this mode (else its coarse NDIV mismatches the springs).

RCSA comparison (`C:/Dev/adina-work/SPJ1/SP_BCW_BG_verification.rcnx`), same beam/plate/bolts, V = 40 kip:
- BG on W24X68, RCSA cope Dc1 = 1.09 in, Ct = 4.78 in: ADINA 9.60 / 11.15 / 10.82 / 8.43 kip
  (max 11.15 / 17.9 = 0.62); RCSA OK, bolt shear 0.61, critical block shear 0.74.
- BCW on W14X90 web: ADINA 8.75 / 11.26 / 11.26 / 8.74 kip (0.63). RCSA (template "SP BCW" changed to
  4 rows x 1 column) gives NO GOOD, bolt shear capacity 20.5 kip (ratio 1.96): RCSA designs this
  configuration with a much larger bolt-group eccentricity than the bolt-line inflection assumed here.
  Re-run ADINA with `basis` = `weld` to see the effect of moment at the bolts; review the RCSA basis.
Plate peaks at the weld ends on a web support (150-220 ksi) are corner singularities.

Options on SPJ1 (V = 40 kip; `C:/Dev/adina-work/sp_opts/<variant>`, equilibrium 40.0 kip in all):
- `holes` (plate and beam web): bolts 8.27 / 11.73 / 11.73 / 8.27 (same as rigid), plate peak 78.8 ksi.
  BG with `holes`: 9.55 / 11.18 / 10.85 / 8.42 kip (rigid 9.60 / 11.15 / 10.82 / 8.43).
- `bearing`: 8.42 / 10.61 / 10.58 / 10.38 kip (bottom -> top); Rult 23.9 kip (bolt shear) except the bottom bolt
  downward (plate tearout, lc = 1.09 in, 19.0 kip): the softer bottom bolt sheds load to the others.
- `plastic`: 8.01 / 11.99 / 11.99 / 8.01 kip, plate plastic strain 0.37 %.
- all three, `max_factor` 1.6 (64 kip, 16 steps, converged): bolts 13.5-17.0 kip, plate strain 11.3 % (> 5 %).
- SPJ1W (weld springs, 3/16 both sides, throat 0.265 in): 16.1 ksi mean, 28.4 interior peak, 68.8 at the end
  node; with all three options at 64 kip: 25.9 / 47.1 / 79.9 ksi.

## Limits
Default elastic; standard holes; one bolt column; BCW without copes; BG with the beam top flush with the
girder (top cope only). Bearing springs: X and Z uncoupled (resultant may exceed Rult by up to sqrt 2 under
combined load), no hole clearance or slip. Holes: plate and beam web only (the support is welded). Plastic: no fracture or bolt failure
(read the bolt forces against Rult).
