# RAM Connection Skills

Agent skills for automating RAM Connection (RCSA) steel connection workflows through the RAM Connection
MCP server.

## rcsa-to-adina

[`.github/skills/rcsa-to-adina`](.github/skills/rcsa-to-adina/SKILL.md) turns a connection designed in RAM
Connection into an ADINA finite-element model and compares the ADINA results with the RCSA design checks.

The agent:
1. reads the joint, the connection properties, the loads and the RCSA design result through the RCSA MCP;
2. picks the connection family and asks for the modelling options;
3. writes an ADINA AUI input file (`<case>.in`) and a post-processing batch (`post.plo`);
4. optionally runs ADINA and summarises the results (bolt forces, prying, weld force per inch, reactions);
5. reports an ADINA vs RCSA comparison table with the assumptions and limitations.

The models are linear-elastic shell models meant to verify how forces are distributed in the connection.
They are not a design method: RCSA's code checks remain the design basis.

How the skill works (architecture, how bolts, welds and contact are modelled, options, limitations):
[docs/how-it-works.md](docs/how-it-works.md).

### Connections

**v1 (released):** single plate (BCF, BCW, BG), double clip angle (bolted or welded legs; BCF, BCW, BG),
shear end plate (bolted or welded to the support; BCF, BCW, BG), unstiffened seat (bolted or welded; BCF,
BCW), moment end plate 4E (column flange, beam splice), flange-plated moment (BCF), base plate.

**Beta (implemented, with an open point stated to the user):** single tee, directly welded moment, corner
gusset, flange-plate beam and column splices, web-plate column splice, HSS end-plate splice, four-angle beam
splice, fully welded beam splice, column cap plate.

See [`references/families.md`](.github/skills/rcsa-to-adina/references/families.md) for the RCSA classes and
the status of each family.

### Requirements

- An agent client with Agent Skills support (e.g. VS Code with GitHub Copilot, Claude Code).
- RAM Connection with its MCP server connected to the client.
- Python 3 (standard library only) to build the models.
- ADINA 27 (optional): only to run the models; the `.in` files can be generated without it.

### Installation

Clone this repository and open it as a workspace in VS Code: skills under `.github/skills` are discovered
automatically. For other clients, copy `.github/skills/rcsa-to-adina` to the skills folder that client reads.

### Usage

With RAM Connection open, ask the agent for example:

> Create an ADINA model of joint 4 in RAM Connection and compare it with the RCSA results.

Command-line use, from `.github/skills/rcsa-to-adina/scripts` (output folder without spaces):

```powershell
python build.py shear_end_plate ..\examples\shear_end_plate_EPBCF.json C:\Temp\EPBCF
python validate.py C:\Temp\EPBCF      # runs ADINA, writes validation.json
```

In ADINA: File > Open Batch > `<case>.in`, run ADINA Structures, then open `<case>.por` or `post.plo`.

### Development

After changing `scripts/aui.py` or a family, check that every example still builds the same model:

```powershell
python .github\skills\rcsa-to-adina\scripts\regress.py
```

Use `regress.py --update` only after the changed cases have been validated in ADINA. Modelling rules and the
lessons behind them are in [`references/pitfalls.md`](.github/skills/rcsa-to-adina/references/pitfalls.md).
