# Where the numbers come from

| File | Source | How sure |
|---|---|---|
| `hardpoints/REV12.yaml` | Team Lotus hardpoint sheet, REV12 | As designed |
| `kinematics/REV12/` | Computed from the hardpoints by `tools/update_kinematics.py` | Exact for rigid links |
| `tires/example_tire.yaml` | **Made up.** Typical numbers for a racing slick, not fitted to any test | Only there so the sim runs |
| `motors/DTI_F-MOT-A/` | DTI F-MOT-A specification V1.2 (efficiency data by Fischer Elektromotoren), figures 4 and 5, and the DTI loss table | Efficiency read off the figure to about 0.3 points. Rotor inertia is a placeholder |
| `packs/REV12_136s1p/` | Discharge tests of the Melasta SLPBA580140 cell at 6 A and 95 A | Two cells, room temperature. Wiring resistance not included |
| `aero/REV11_CFD.yaml` | REV11 CFD sweeps | Last year's car |
| `tracks/Michigan_2023_autocross.csv` | Centerline of the 2023 Michigan autocross course | Track width is not known |

Notes on the motor map: below 2,000 rpm and above 26 Nm the figure has no data, so the tool extends it from the losses
(see `tools/update_motor.py --help`). At low torque and low speed the figure shows about 97 %, which is higher than the
loss table suggests, because iron loss should weigh more there. It is used as printed. Little energy flows in that corner.

## Tire data

The Tire Test Consortium agreement keeps its data inside each member school. It may not be given to other people or put
on the internet. This repository therefore holds no test data, no coefficients fitted to test data and no
relaxation lengths taken from it. Members can make their own file from their own copy with `tools/update_tire.py --private`.
If you publish results that used it, follow the agreement: de-identified graphs or tables only, with thanks to the FSAE
Tire Test Consortium and the Calspan Tire Research Facility.
