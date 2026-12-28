# Simulation and sizing sums

Desk calculations for Explorer 6 (rover 2A), Gecko (crawler 2B) and the earlier steel rover kit. Each script reads
the CAD or parameter files, writes a JSON result to `sim/out/` and prints a summary. Evidence label of the outputs:
**Calculated** (or **Simulated** where a model runs over time); the inputs keep their own labels (Assumption,
Supplier-published, Owner). Nothing here is measured until the owner's bench results arrive (`bench_owner.py`).

| Script | What it answers | Output |
|---|---|---|
| `rover_sizing.py` | Drive sizing for the four-wheel steel kit: ramp, acceleration and turn load cases (D-021) | `out/rover_sizing.json` |
| `forklift_check.py` | Forklift pack: tipping, axle loads, steering and lift drive (D-021, D-024) | `out/forklift_check.json` |
| `power_split.py` | Two-pack power split: current per pack, run time, brown-out (D-025) | `out/power_split.json` |
| `offroad_check.py` | Off-road pack: pivoting front axle, kerb climb, tyres (D-026) | `out/offroad_check.json` |
| `righting_check.py` | Can a rounded shell roll the robot back onto its wheels? | `out/righting_check.json`, `.png` |
| `rover2_check.py` | Explorer 6 sizing: mass and centre of mass, rocker-bogie geometry, drive (D-027) | `out/rover2_check.json` |
| `rover2_contact.py` | Do all six wheels keep the ground on steps, ditches and slopes? (standing still) | `out/rover2_contact.json` |
| `rover2_hop.py` | Is a hop module worth fitting? (D-030) | `out/rover2_hop.json` |
| `rover2_loads.py` | Explorer 6 load cases and mass baseline for the weight reduction (D-033) | `out/rover2_loads.json` |
| `rover2_pivot.py` | Arm pivot bearings and bolts the FEA does not cover (D-039) | `out/rover2_pivot.json` |
| `crawler_adhesion.py` | Gecko: what the adhesion module must give to stay on a steel wall | `out/crawler_adhesion.json` |
| `crawler_drive.py` | Gecko: four wheels or two tracks over a weld bead | `out/crawler_drive.json` |
| `crawler_transition.py` | Gecko: could it drive from the floor onto the wall by itself? | `out/crawler_transition.json` |
| `crawler_magwheel.py` | Gecko: what a crawler on magnetic wheels would take (D-032) | `out/crawler_magwheel.json` |
| `elec_model.py` | Electrical power of a small servo or gearmotor from torque and speed (D-013), with `elec_params_datasheet.json` | used by tests |
| `e6_model.py` | Explorer 6 for the simulators: one robot description (`cad/rover/out/rover2_links.json`) to MuJoCo and URDF (CP-V9) | `explorer6/explorer6.xml`, `scene.xml`, `explorer6.urdf` |
| `e6_checks.py` | Explorer 6 moving in MuJoCo against the paper sums: CP-R2 standing cases, kerb climb and drop, slope start/stop, e-stop coast in each setup (DC motor + 3 A model; each run at two time steps; on the slope the worst of five starts) (CP-V10), about 15 min | `out/e6_checks.json`, `product/rover/E6_SIM_CHECKS.md` |
| `e6_grid.py` | Explorer 6 v1.1: the VL53L5CX grid sensor model, its hand-sum and datasheet checks and the mounting sweep (CP-N2, D-048), about a minute; writes `out/e6_grid_check.json`. Results: `product/rover/E6_GRID_SENSOR.md` |
| `e6_floor.py` | Explorer 6 v1.1: records the grid sensors while the robot drives over blocks, edges, ramps and a kerb, and runs the real floor logic (`rover_floor.h`) on them (CP-N3, D-048), under a minute; writes `out/e6_floor_check.json`. Results: `product/rover/E6_FLOOR_LOGIC.md` |
| `sil/` | Software-in-the-loop: the real brain firmware (SalboticsRobot.cpp) and drive board logic (drive::Board) built into a DLL and driving the MuJoCo robot (CP-V11a); `sil/e6_sil_checks.py` checks the speed loop, setups and guards and settles the E6_MOTION values (CP-V11b); see `sil/README.md` | `sil/build/e6_sil.dll` (git-ignored), `out/e6_sil_checks.json`, `product/rover/E6_SIL_CHECKS.md` |
| `bench_owner.py` | Feeds the owner's measured bench values back into the sums (D-038) | used by the sums |

Run any script from the repository root, for example `python sim/rover2_check.py`. The tests in
`base_station/tests/` re-run the sums and check the results.

Explorer 6 is modelled standing still here (`rover2_contact.py`) and in the FEA. For moving simulation (D-040) the
MuJoCo and URDF models come from one robot description (CP-V9, `e6_model.py`): the CAD's exact masses and inertias,
the rockers coupled by the differential, the knees as speed-limited hinges, wheels as cylinders and one box per CAD part
of 20 g or more for contact. `python sim/e6_model.py --check` drops it on a floor and prints the wheel loads (about
19.5 N each, as `rover2_contact.py` flat). View it: `python -m mujoco.viewer --mjcf=sim/explorer6/scene.xml`.
