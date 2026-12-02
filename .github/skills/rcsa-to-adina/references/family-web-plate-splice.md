# Family: web-plate column splice (`Bentley.AISC.SPlateBSCS`)

> **Beta:** one reference case; the elastic outer-bolt force exceeds the single-bolt strength while RCSA's
> ICR group passes (0.98), so the comparison needs the ductility caveat until nonlinear bolts are available.

Module: `scripts/families/web_plate_splice.py`. Example: `examples/web_plate_splice_SPCS.json`.
Implemented: single (or double, `plate.double`) web splice plate, bolted to both column webs with one row of
nc bolts across the web per part, same section above and below, axial + strong-axis shear. The flanges are not
spliced by this connection (combine with `flange_plate_splice` orientation=column for a full splice). Welded
plates, several rows, fillers: planned.

## Read from RCSA (rcsa-mcp)
Joint type `COLUMN_SPLICE` (forces on both members: axial, v2; RCSA Loads: `Axial`, `V2`).
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
s = {k: c.get_property(k, "") for k in ("LPlateTp", "LPlateB", "LMemberPlateBoltsBolt", "LMemberPlateBoltsSpaH",
     "LPlateLev", "LPlateLeh", "efL")}
n = {k: c.get_property(k, 0) for k in ("LMemberPlateBoltsNcol", "LMemberPlateBoltsNrow")}
double = c.get_property("Np", False)
```

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `plate.t`, `plate.length`, `plate.double` | `LPlateTp`, `LPlateB` (per part, from the splice), `Np` | width = 2 Leh + (nc - 1) g |
| `bolts.n/gage/leh/lev/ef/dia` | `LMemberPlateBoltsNcol/SpaH`, `LPlateLeh`, `LPlateLev`, `efL`, `LMemberPlateBoltsBolt` | row at length - Lev from the splice; column ends at row - ef |
| `load.P`, `load.V` | `Axial`, `V2` | P < 0 compression |

Model: column along global Z, bottom stub fixed, top stub end loaded with P (uniform stress), V on the web and a
flange couple so that M = 0 at the splice line; plate on the web face, bolts single (double) shear with spiders.
Groups: flanges 1, web 2, plate(s) 4/5, bolts 7. Output: per bolt shear resultant with the axial (S) and depth
(T) components; bottom part first, across the web.

## Compare
| ADINA | RCSA |
|---|---|
| max `bolt_shear` | `ConnectorBeamBoltShear` / `BoltGroupEffectiveStrength` (resultant on the group, ICR) |
| sum of `bolt_s_axial` / `bolt_t_depth` per part | P / V2 |

Reference (SPCS, RCSA joint 17 of `SP_BCW_BG_verification.rcnx`, `SP_CS_1/2PL_4B1`: W14X90, PL 1/2 A36,
4 bolts 1" A325-N at 3 in per part, P = -100, V2 = 40 kip): RCSA resultant 107.7 kip on the group, eccentric
group strength 109.9 kip, ratio 0.98 (status warning: plate width 11.5 > 11.38 clear web).
ADINA (`skill_tests/SPCS`): sums per part 100.0 (axial) / 40.0 (shear); bolt resultants across the web
10.2 / 23.6 / 27.5 / 47.4 kip: the shear V at the splice line acts 4.25 in from the bolt row and the elastic
group takes that moment as a gradient of axial bolt forces (outer bolt 47.4 kip = 1.76 x the uniform 26.9;
single-shear strength 31.8 kip). The RCSA ICR strength (109.9 kip for 4 bolts) relies on bolt deformation
capacity that the elastic model does not represent.

## Limits
Elastic; no hole clearance or pretension; flanges not spliced; column ends do not bear.
