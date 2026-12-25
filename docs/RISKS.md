# Risk register

| ID | Risk | Likelihood | Impact | Mitigation | Owner |
|---|---|---|---|---|---|
| R7 | License contamination (GPL/AGPL/unlicensed code) | Low | High | AGENTS.md rule 6; review THIRD_PARTY.md every CP | Claude |
| R8 | Parts discontinued or out of stock | Medium | Low | Official stores; record SKUs; alternatives per part | Claude |
| R10 | The one laptop or its drive lost. **Happened 2026-12-16:** the external SSD failed; the repository came back from GitHub, the ROS 2 / Gazebo set-up did not | Medium | High | Push finished work to GitHub; tool versions are pinned in `base_station/requirements.txt` and the workflow | Owner |
| R11 | Nothing is measured yet: every motor, servo, knee and sensor number is calculated, simulated, assumed or from a supplier | High | High | One wheel on the bench before the frame or the drive board is ordered (`product/rover/E6_GAPS.md`) | Owner |
| R12 | The build costs more than planned: about half the parts cost is an assumed price | Medium | Medium | Real quotes before ordering; order in stages | Owner |
| R13 | One person holds all the knowledge | High | Medium | Decisions logged, guides and fault cards kept current, tests tie documents to code | Owner |

Robot-specific hazards for Explorer 6 are in [product/rover/E6_SAFETY.md](../product/rover/E6_SAFETY.md).
