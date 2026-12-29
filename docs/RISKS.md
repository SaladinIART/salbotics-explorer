# Risk register

| ID | Risk | Likelihood | Impact | Mitigation | Owner |
|---|---|---|---|---|---|
| R7 | License contamination (GPL/AGPL/unlicensed code) | Low | High | AGENTS.md rule 6; review THIRD_PARTY.md every CP | Claude |
| R8 | Parts discontinued or out of stock | Medium | Low | Official stores; record SKUs; alternatives per part | Claude |
| R10 | The one laptop or its drive lost. **Happened 2026-12-16:** the external SSD failed; the repository came back from GitHub, the ROS 2 / Gazebo set-up did not | Medium | High | Push finished work to GitHub; tool versions are pinned in `base_station/requirements.txt` and the workflow | Owner |
| R11 | Nothing is measured yet: every motor, servo, knee and sensor number is calculated, simulated, assumed or from a supplier | High | High | Tyre grip, then one wheel on the bench, before the frame or the drive board is ordered; what to measure first is worked out in `product/rover/E6_UNCERTAINTY.md`, with a stop limit at each step in `product/rover/E6_STEPS.md` | Owner |
| R12 | The build costs more than planned: about half the parts cost is an assumed price | Medium | Medium | Real quotes before ordering; order in stages | Owner |
| R14 | Nobody outside the project has used it: no class, no builder, no other reviewer | High | High | One-command start (`start.py`), report forms (`CONTRIBUTING.md`), 3 to 5 students before any money (`product/rover/E6_STEPS.md`) | Owner |
| R15 | Cheaper rovers that others have really built exist (JPL Open Source Rover, Sawppy, ExoMy) | High | Medium | Do not compete on the rover; put the teaching of safe behaviour and faults first (`product/rover/E6_SWOT.md`) | Owner |
| R13 | One person holds all the knowledge | High | Medium | Decisions logged, guides and fault cards kept current, tests tie documents to code | Owner |

Robot-specific hazards for Explorer 6 are in [product/rover/E6_SAFETY.md](../product/rover/E6_SAFETY.md).
