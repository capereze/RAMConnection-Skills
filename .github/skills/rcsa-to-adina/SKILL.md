---
name: rcsa-to-adina
description: "Use when converting a RAM Connection (RCSA) connection into an ADINA finite-element model: read the joint and connection through the RCSA MCP, write an ADINA AUI input file (.in) and post-processing batch (.plo), optionally run ADINA, and compare the results with the RCSA design checks. AISC families: single plate, moment end plate (4E, beam splice), base plate, double clip angle, shear end plate, single tee, unstiffened seat (bolted or welded; column flange, column web or girder), flange-plated and directly welded moment, flange-plated, web-plate, HSS end-plate, four-angle and fully welded splices, column cap plate, corner gusset (GPlateCBB). Keywords: RCSA, RAM Connection, ADINA, AUI, finite element verification."
---

# RCSA -> ADINA connection models

Generates an ADINA AUI command file from an RCSA connection so the user can open it in ADINA
(File > Open Batch), build the model, run the solver and post-process. No ADINA MCP is required to
produce the file; a local ADINA is only needed to validate it (`scripts/validate.py`).

## Workflow
1. **Read the connection from RCSA** (rcsa-mcp): load `rcsa-core`, `rcsa-joints`, `rcsa-assignment`,
   `cdf-connections`, `cdf-design-results` first. Get the joint (`model.get_joint(id)`), its connection
   (`model.connections_for(joint)[0]`), `class_name`, member sections and the connection properties listed in
   the family reference (look a property up with `read_skills(["cdf-connections/assets/property-tables/AISC/<Class>"],
   query="<PropertyName>")` instead of loading the whole table; `names=[...]` only matches when the name is
   wrapped in backticks, e.g. ``"`tp`"``). Design the connection and keep, for the comparison:
   ```python
   dr = c.design()
   caps = [(k.location, k.description, k.name, k.ratio, k.solicitation_str, k.value_str, k.references,
            k.critical_load_id) for k in dr.capacities]
   gov = dr.critical.critical_load_id          # governing load case -> its row of c.get_table("Loads")
   ```
   Save the capacities as `<out_dir>/rcsa.json` for step 7: a list of
   `{"name", "location", "description", "ratio", "solicitation_str", "value_str", "value", "references"}`.
   **Units:** `value`, `solicitation` and table numbers are in the model units (`engine.configuration.units`,
   e.g. `KIP_FT`: a weld capacity of 365.4 is kip/ft). Always save `value_str` (it carries the unit) and do
   not convert by hand: `compare.py` converts from `value_str`, and the builder's `qty()` (scripts/common.py)
   converts property strings such as `"1.5 in"` or `"200 kip*ft"`. Record the model units in the report.
   Model the load of the governing case (`critical_load_id` of the capacities the family compares). A class
   that rejects the joint (e.g. HSS-only EndPlateBS / MEPlateBCW) raises on assign: see `cdf-connections`,
   "Connections that reject their host joint".
   Optional: save the RCSA view for the report with `model.save_joint_image(joint, path, overwrite=True)`.   The path must be inside the MCP's allowed folder (in VS Code the workspace folder; `get_status` may list
   none even when one is enforced, the error message names it). If `<out_dir>` is not allowed, save inside the
   allowed folder and move the file to `<out_dir>\\rcsa.png` from the terminal.

   **Geometry pre-check** (RCSA does not always flag these): bolt rows fit the part
   (2 lev + (n - 1) pitch <= plate / angle length), transverse edge distances add up to the part width
   (leh + gage + leh, or a + leh on a single plate), edge distances and spacing meet AISC J3.3/J3.4. If the RCSA
   values are inconsistent, tell the user which values disagree and by how much before going on; never
   adjust them silently. `build.py` repeats the edge/spacing checks (GEOMETRY WARNING) and turns a
   family's fit error into GEOMETRY CHECK FAILED with the same instruction.
2. **Pick the family** from [families](./references/families.md) by `class_name`. If the class is not
   implemented, say so; do not improvise a model outside the verified blocks. If its status is **beta**, tell
   the user before step 3, quoting the open point from the family reference ("Beta: ..."), and repeat it in
   the report; continue only if the user agrees.
3. **Ask for the modelling options — required, before writing any parameters.**
   After reading the connection and picking the family, show the user the
   family's optional modelling levels (the "Optional modelling levels" table in
   the family reference), with the defaults marked and a one-line effect for
   each, and ask which to use. Use tappable choices (ask_user_input) when
   available. Do not write the parameters JSON or run build.py until the user
   answers. Skip this step only if the user already named the options or
   said "use the defaults".
4. **Write the parameters JSON** (schema in the family reference; example in `examples/`). Use RCSA
   values and units kip-in. Record every value that RCSA does not provide as an assumption. Section
   dimensions come from the RCSA section database when it is installed; otherwise (or to override) add a
   `"sections"` table: `{"W 14X22": {"d": 13.7, "bf": 5.0, "tw": 0.23, "tf": 0.335}, ...}` (W/WT d, bf, tw, tf;
   L/LU a, b, t; HSS_SQR/HSS_RECT a = height, b, t = design wall). The RCSA MCP gives section names only.
   Prefer copying the rows from the RCSA database on a machine that has it
   (`python scripts/sections.py "W 18X35" "W 14X90"`) over typing them. Hand-entered rows are checked on
   build (W/WT area against the nominal weight, L/HSS dimensions against the name); a failure names the
   section.
5. **Build**: `python scripts/build.py <family> <params.json> <out_dir>` (out_dir without spaces).
   Produces `<case>.in`, `post.plo`, `model_info.json`. This file-generation step does not require the
   ADINA MCP, an ADINA installation, or a live AUI.
6. **Optional solver validation** (only when local ADINA is installed):
   `python scripts/validate.py <out_dir>`. It must report `input_errors: []`, `endcode: 0` and the
   family summary. Check equilibrium (reaction = applied load). If ADINA is unavailable, skip this step
   and report that solver validation was not run; do not block file generation.
7. **Report**: generated files, how to open them, assumptions, ADINA vs RCSA comparison table, and the
   limitations (elastic shells, local peaks are singular). After validation, `python scripts/compare.py
   <out_dir> <out_dir>/rcsa.json` writes `comparison.md` / `comparison.csv`: every RCSA check, and for the
   checks the family maps (bolt shear per bolt or plane, weld kip/in) the ADINA demand and ratio on the same
   basis; add the family-specific quantities of the family reference by hand. Name each RCSA check by
   its `location - description` with the ratio, demand / capacity strings and code `references`; the
   family references use the `name` (e.g. `ConnectorSupportWeldShear`) only as the lookup key. When `location`
   is empty and two checks share a description (e.g. both "Weld capacity" on an end plate welded to the beam
   and to the support), say which part it is (beam side / support side) from the `name`.
   **Comparison basis:** bolt shear is compared per shear plane against phi Rn of one bolt. The table gives
   the number of planes (n) and RCSA's effective planes (capacity / phi Rn). When effective < n, RCSA uses an
   eccentric bolt group (instantaneous center method): say so in the report, quote both numbers, and explain
   that the RCSA ratio (group, ductile) and the ADINA ratio (most loaded bolt, elastic) are on different bases
   before interpreting either.

## Opening the file in ADINA (optional, for the user)
These are manual steps for when ADINA is available; they are not required to generate the deliverables.
1. ADINA AUI, Pre-processing: File > Open Batch > `<case>.in` (builds the model and writes `<case>.dat`).
2. Solution > Run ADINA Structures (or `adinas -b <case>` in the folder).
3. Post-processing: File > Open `<case>.por`; or File > Open Batch > `post.plo` for the result listing.

## Rules
- Never build before the user has chosen the modelling options (step 3),
  even when the defaults seem adequate.
- Beta families (families.md) always carry their open point in the conversation and in the report.
- Follow [pitfalls](./references/pitfalls.md): each item cost a failed run before.
- Build geometry only from the blocks in [blocks](./references/blocks.md); extend `scripts/aui.py`
  for a new block and verify it on a reference case before using it in a family.
- Column always along global Z; short member stubs loaded to reproduce the RCSA design basis.
- Report file generation, solver validation, and GUI loading as separate statuses. Never claim the model is loaded in ADINA just because the `.in` was generated. If live-AUI tools are unavailable and the user only requested files, provide the manual opening steps instead of treating live apply as a prerequisite.
- Never report point peaks at bolt spiders, weld ends or plate corners as design stresses.

## Files
- `scripts/aui.py` - AUI writer (geometry registry, verified commands, rotation to Z-up).
- `scripts/sections.py` - section dimensions from the params `sections` table or the RCSA section database.
- `scripts/supports.py` - interchangeable support blocks (W column flange, W column web, girder) used by the
  shear-connector families; a new support (e.g. HSS column face) is one new verified block there.
- `scripts/welds.py` - fillet welds as shell strips + interface springs (weld force per inch).
- `scripts/families/<family>.py` - `build(params)`, `plo(case)`, `summarize(pls_text)`.
- `scripts/build.py`, `scripts/validate.py`, `scripts/compare.py` - CLI (build, run ADINA, ADINA vs RCSA table).
- `scripts/regress.py` - rebuilds every example and compares with `examples/reference_hashes.json`. Run it
  after any change to `aui.py` or a family; `--update` only after the changed cases pass `validate.py`.
- `references/` - blocks, pitfalls, families catalog and per-family references.
- `examples/` - parameter files of the verified reference cases.
