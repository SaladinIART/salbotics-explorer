# Salbotics Explorer: Explorer 6 and Gecko

Two small field robots that share one brain (an ESP32-S3 carrier board, the same firmware library and a phone dashboard):

- **Explorer 6**: a six-wheel rocker-bogie rover with knee joints that lift the belly, four steered corners and a hardware e-stop. Current CAD mass about 12.0 kg (Calculated).
- **Gecko**: a magnetic wall crawler, placed by hand on a tether.

> Status: design, simulation and desk checks are done; nothing has been built or bench-tested yet. Every number in this repo carries an evidence label (Assumption / Calculated / Simulated / Bench-tested / Physically validated, see [docs/EVIDENCE.md](docs/EVIDENCE.md)).

## Try it now, without a robot

The robot's real control program drives a simulated Explorer 6 on your own computer. You need Python 3.12 and this repository:

    python start.py

Hold the Up arrow. Press E for the emergency stop, on the flat first, then on the slope (F3). What the robot does there is
[lesson 1](product/rover/manual_e6/lesson_1_simulator.md). It worked, or it did not? [Tell us](CONTRIBUTING.md).

Thinking of building one? Read [what it costs, in steps, and which other rovers exist](product/rover/E6_STEPS.md) first.

## How AI was used in this project

*As of 4 December 2026.*

**Tools:** Claude Code with Claude Opus 5.5 (high effort) wrote almost every commit; each commit's `Co-Authored-By` line names the model. OpenAI Codex with GPT-6.2 Astra (medium reasoning) reviews selected work independently, run read-only.

**What the AI did:** wrote most of the CAD scripts, calculation scripts, firmware, tests and render scripts, and first drafts of many documents.

**What I did:**
- Set the requirements and limits, and split the work into checkpoints (CPs).
- Made the design decisions. Each one is in [docs/DECISIONS.md](docs/DECISIONS.md) with its reason and what would make me reopen it.
- Set pass/fail criteria **before** each check runs; changing them later needs a decision entry ([docs/EVIDENCE.md](docs/EVIDENCE.md)).
- Reviewed the output, rejected or redirected what was wrong, and checked key numbers by hand.

**How it is checked:**
- Over 750 Python checks tie the CAD, simulations, parts lists and manuals together (757 pass, 4 skipped, 30 Dec 2026), plus firmware host tests.
- A second AI model reviews selected work independently.
- Every number carries an evidence label (see the status note above).

**Evidence status:** design, simulation and desk checks only. **Nothing has been built or bench-tested yet.** A passing software check proves code behaviour, not robot behaviour.

**Mistakes the AI made, and how they were caught:**
1. **Bearings over their rating.** Claude Opus 5.5 recommended 6705 bearings without checking their rating and left out the arm's side moment. Following the load into the joint showed about 1,647 N on each bearing against about 838 N static (Calculated). The first fix also failed a later check. The pivots were re-sized and rechecked (D-039 reopened on 30 Nov 2026; D-043).
2. **A force sweep that missed its endpoint.** The knee-actuator table stepped in 2° and stopped short of the end of travel, where force is highest. The independent Codex review caught it; the peak went from 78 N to 80.4 N (D-029 correction, 18 Nov 2026).
3. **Wiring that didn't match across documents.** An I/O list generated from the pin map, schematic, harness, CAD and firmware found both knees on one motor channel, knee position sensors not read, the IMU and distance sensors missing from the CAD, and no hardware e-stop. All were corrected on paper before any board was ordered (D-041, D-042).

**Data:** no employer or confidential data was given to AI tools.

## Where things are

| Folder | Contents |
|---|---|
| `cad/rover/` | FreeCAD scripts that build the robots, plus FEA, fits, datums, fasteners and 2D topology checks. Results in `out/` (small JSON, pictures, laser-cut DXFs) |
| `sim/` | Sizing, contact, loads, hop, pivot, off-road, righting and crawler adhesion models, with results in `sim/out/` |
| `firmware/` | ESP32-S3 rover firmware, the `SalboticsRobot` Arduino library with examples, `rover_core` logic, drive-board firmware (RP2040) |
| `ros2/` | ROS 2 Jazzy bridge to the robot's WebSocket |
| `product/rover/` | Plan, hardware and wiring lists, I/O list, safety, bench stages, build manuals for Explorer 6 and Gecko, PCB (KiCad) |
| `base_station/tests/` | Python checks that tie CAD, sims, parts lists and manuals together |
| `docs/` | Decision log, evidence rules, safety checklist, risks |

For Explorer 6 as a whole (what it is, the problems met, the solutions, the next version): [product/rover/E6_TECHNICAL_REPORT.md](product/rover/E6_TECHNICAL_REPORT.md).
An optional lidar with a live map, designed and simulated but not built: [product/rover/E6_MAP_PACK.md](product/rover/E6_MAP_PACK.md).

Start with [product/rover/STAGE2_STATUS.md](product/rover/STAGE2_STATUS.md), then [product/rover/PLAN.md](product/rover/PLAN.md) and [docs/DECISIONS.md](docs/DECISIONS.md).

## Build and test

    # Python checks
    cd base_station && python -m pytest -q
    # Firmware host tests (Linux: gcc; Windows: see firmware/tools/zigcc/README.md)
    pio test -d firmware -e native
    # Rover firmware
    pio run -d firmware -e rover
    # CAD (FreeCAD 1.1, headless)
    "<FreeCAD>/bin/python" cad/rover/build_rover2.py

Generated CAD (`*.FCStd`, `*.step`) is not committed: run the scripts, or download a milestone copy from the Releases page.

## Related

Explorer 6 and Gecko grew out of an earlier wheel-leg test bed. Decision numbers (D-0xx) are shared with another repository, so gaps in the sequence are expected.

License: MIT ([LICENSE](LICENSE)); details in [NOTICE.md](NOTICE.md).

**Costs are estimates.** Every "RM" figure (columns `unit_rm` / `total_rm` in the parts lists) is an estimated cost from published supplier list prices on the date shown, with assumed exchange rates: planning figures, not quotes or sale prices. See [NOTICE.md](NOTICE.md#costs-are-estimates).
