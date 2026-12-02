# Families (AISC)

Status: **v1** = released: validated against RCSA, comparison explainable, no open RCSA question;
**beta** = implemented and regression-tested, but with an open point (stated in the family reference as
"Beta: ...", told to the user before building and repeated in the report); **planned** = phase in brackets.
A family moves from beta to v1 when its open point is closed and one more reference case agrees with RCSA.
RCSA checks in the family references are given by `Capacity.name` (lookup key); report them to the user by
`location - description` (see SKILL.md, step 7).

| Family | RCSA classes | Blocks | Compare with RCSA | Status |
|---|---|---|---|---|
| [Single plate](./family-single-plate.md) | SPlateBCF, SPlateBCW, SPlateBG | B1-B4, B8 | bolt shear per bolt, reactions | **v1** (BCF, BCW, BG) |
| Single plate (others) | DoubleShearPlate*, SPlateBS* | B1-B4, B8 | bolt shear | planned (2) |
| [Moment end plate](./family-moment-end-plate.md) | MEPlateBCF (4E), MEPlateBeamSplice (4E, `support: splice`) | B1-B3, B5, B6 | bolt tension, prying | **v1** (4E) |
| Moment end plate (others) | MEPlateKneeBCF, MEPlateColumnPost, 4ES/8ES | B1-B3, B5, B6 | bolt tension | planned (2-3) |
| [Base plate](./family-base-plate.md) | BasePlate (rectangular, P + M33) | B1-B3, B7 | anchor tension, bearing | **v1** |
| [Double clip angle](./family-clip-angle.md) | CAngleBCF, CAngleBCW, CAngleBG (bolted, or either leg welded) | B1-B4, B6, B8 | bolt shear beam/support side, leg prying, weld kip/in | **v1** |
| [Shear end plate](./family-shear-end-plate.md) | EPShearBCF, EPShearBCW, EPShearBG (bolted or welded to the support) | B1-B4, B6, B8 | bolt shear, prying, weld kip/in | **v1** |
| [Single tee](./family-tee.md) | TeeBCF, TeeBCW, TeeBG (bolted, or stem / flange welded) | B1-B4, B6, B8 | bolt shear, bolt tension with prying, weld kip/in | **beta** |
| [Unstiffened seat](./family-seat.md) | USeatBCF, USeatBCW (bolted, or welded to the column; top angle on top) | B1-B4, B6, B8 | seat bolt shear / weld kip/in, bearing, web local | **v1** |
| Clip angles / tees / shear end plate (others) | single angle, tee BottomLateral/Full stem welds, TeeBracket | B1-B4 (+B5) | bolt shear, leg prying | planned (2) |
| Moment end plate to HSS column | MEPlateBCW (RCSA: rectangular HSS support only) | B1 (HSS), B3, B5 | bolt tension, wall bending | planned (4) |
| Seats (others) | seats welded to the beam, SSeat*, (Un)StiffenedSeatedHSS* | B1-B4, B6 | seat bearing, bolts/welds | planned (2) |
| [Flange-plated moment](./family-flange-plate.md) | FPlatesBCF (bolted to beam, welded to column) | B1-B4, B8 | flange-plate force, bolt shear | **v1** |
| Flange-plated moment (others) | welded FPlatesBCF, FPlatedBCW, FPlateBG | B1-B4 | flange-plate force, bolt shear | planned (2) |
| [Directly welded moment](./family-direct-weld.md) | DWeldedBCF (no stiffeners) | B1-B3, B8 | column flange/web stresses, Pf | **beta** |
| Directly welded moment (others) | DWeldedBCF with stiffeners, DWflangesBCW, FullyWeldedBCF | B1-B3 | weld forces, panel zone | planned (2) |
| [Corner gusset](./family-gusset.md) | GPlateCBB (HSS slotted welded or 2L bolted brace; gusset welded to beam; welded, clip angles or single plate to column) | B1-B4, B6, B8 + spring lines | UFM interface forces, Whitmore, brace and clip bolts | **beta** |
| Gusset / bracing (others) | GPlateCBB bolted/clip interfaces and angle braces, GPlateCVR/VXB/BP, GussetPlateCCB/TGB, HorizontalGusset* | B1-B4 | Whitmore, UFM interface forces | planned (3) |
| [Flange-plated beam splice](./family-flange-plate-splice.md) | FPlatedBS, CSFPlatesCS (bolted, outside plates) | B1-B4, B8 | bolt shear per row, plate force | **beta** |
| [Web-plate column splice](./family-web-plate-splice.md) | SPlateBSCS (bolted, one row per part) | B1-B4, B8 | bolt resultants, eccentric group | **beta** |
| [HSS end-plate splice](./family-hss-end-plate-splice.md) | EndPlateBS, EndPlateCS (HSS rect, bolts on two sides) | B1-B3, B5, B6 | bolt tension, contact, bolt shear | **beta** |
| [Four-angle beam splice](./family-angle-splice.md) | BS4AnglesBS (all bolted) | B1-B4, B6, B8 | bolt shear per plane, outstanding-leg bolts | **beta** |
| [Fully welded beam splice](./family-full-weld-splice.md) | FullyDWBeamSplice (prismatic, intermediate plate) | B1-B3, B8 + spring lines | flange weld force, web weld | **beta** |
| Splices (others) | FullyDWBeamSplice apex/haunch, EndPlateBS/CS four sides / round | B1-B5 | splice-plate and bolt forces | planned (3) |
| [Column cap plate](./family-cap-plate.md) | CapPlateCC (bolts outside flanges, longitudinal) | B1-B4, B6, B8 | bolt tension, bearing, beam web | **beta** |
| Caps / through / bent plates (others) | CapPlateCC inside/stiffened, ThroughPlate*, BPlate*, BracketPlate | B1-B4 | plate bending, bolts | planned (3) |
| Tubular / PR | TubularChordBranches, TubularMitredKnee*, PRBCF | B1 (HSS), B3 | chord face, branch forces | planned (4) |
| Bolt / weld groups | BoltGroup, WeldGroup | B4 / B3 | elastic vs ICR forces | planned |

Reference RCSA models for future families: `C:\ProgramData\Bentley\Engineering\RAM Connection\<ver>\Data\Testing\Verification Manual Examples\AISC\`.
