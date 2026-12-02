# Family: directly welded moment connection (`Bentley.AISC.DWeldedBCF`)

> **Beta:** a second reference case against RCSA is pending. Use `weld_model: springs` to get the flange
> force (Pf) and weld forces; the default model reports stresses only.

## Optional modelling levels (defaults reproduce the verified elastic model)
| JSON | Values | Effect |
|---|---|---|
| `weld_model` | `rigid` (default), `springs` | Flange and web welds as springs: `welds.top_flange`, `bottom_flange`, `web` (force per inch, profile; gives Pf). |

DWBCFW (W18X35, M = 100 kip-ft, V = 40 kip): flange welds +/-42.0 kip (RCSA Pf = M / (d - tf) = 69.5 kip);
the web takes the rest of the moment near the flanges and 29.6 of the 40 kip shear. Flange weld peak
14-15 kip/in over the column web (flange local bending).

Module: `scripts/families/direct_weld.py`. Example: `examples/direct_weld_DWBCF.json`.
Implemented: beam flanges (CJP) and web welded to the column flange, no stiffeners/doublers, single beam.
Stiffeners, doublers, opposite beam, BCW (DWflangesBCW), FullyWeldedBCF: planned.

## Read from RCSA (rcsa-mcp)
```python
c = model.connections_for(model.get_joint(JOINT_ID))[0].connection()
loads = c.get_table("Loads")          # Axial, V2, M33 (kip*in)
n = {k: c.get_property(k, 0) for k in ("TransverseStiffenersLocation", "WebPanelZoneStiffenersType")}
```

## Parameters (kip, in)
| JSON | RCSA | Notes |
|---|---|---|
| `load.V`, `load.M`, `load.P` | `V2`, `M33` (negative = hogging), `Axial` | tip couple added so M at the face = M |

Groups: column flange 1, column web 2, beam flanges 6, beam web 7.

## Compare
| ADINA | RCSA |
|---|---|
| `expected.flange_force_Pf` = M / (d - tf) | solicitation of all column checks |
| column flange peak (EG1) | `StiffenerTopRightFlangeLocalBending` |
| column web peak (EG2), `expected.panel_zone_shear_stress` | `StiffenerRightLocalWebYielding`, `StiffenerPanelZoneWebShear` |

Reference (DWBCF, RCSA joint 8 of `SP_BCW_BG_verification.rcnx`, `DW BCF`: W18X35 to W14X90,
V = 40 kip, M = -1200 kip-in): RCSA OK, Pf = 69.5 kip, flange local bending 0.49, web local yielding
0.45, panel zone 0.42, web crippling 0.37.
ADINA (`skill_tests/DWBCF`): Z reaction 40.0; column flange peak 41.8 ksi, column web 68.2 ksi
(panel zone nominal tau = 11.9 ksi, sqrt(3) tau = 20.6 ksi), beam flange 112 ksi at the flange tips
(the unstiffened column flange is flexible, so the flange force concentrates at the beam web: the
reason for the RCSA flange local bending check). Peaks at weld ends are singular; use them as trends.

## Limits
Elastic; welds as shared nodes unless `weld_model: springs`; no stiffeners; no column axial force.
