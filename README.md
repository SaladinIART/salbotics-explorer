# Salbotics Explorer: Explorer 6 and Gecko

Two small field robots that share one brain (an ESP32-S3 carrier board, the same firmware library and a phone dashboard):

- **Explorer 6**: a six-wheel rocker-bogie rover with knee joints that lift the belly, four steered corners and a hardware e-stop. Current CAD mass about 11.9 kg (Calculated).
- **Gecko**: a magnetic wall crawler, placed by hand on a tether.

> Status: design, simulation and desk checks are done; nothing has been built or bench-tested yet. Every number in this repo carries an evidence label (Assumption / Calculated / Simulated / Bench-tested / Physically validated, see [docs/EVIDENCE.md](docs/EVIDENCE.md)).

Design decisions are mine; CAD scripts, calculations and firmware were written with AI assistance (Claude, Codex), and the commit history shows it.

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

Explorer 6 and Gecko came out of the earlier test bed, a private wheel-leg test bed in the same Salbotics family. Decision numbers (D-0xx) are shared between the two repos.

License: MIT ([LICENSE](LICENSE)); details in [NOTICE.md](NOTICE.md).

**Costs are estimates.** Every "RM" figure (columns `unit_rm` / `total_rm` in the parts lists) is an estimated cost from published supplier list prices on the date shown, with assumed exchange rates: planning figures, not quotes or sale prices. See [NOTICE.md](NOTICE.md#costs-are-estimates).
