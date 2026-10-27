# the earlier test bed simulation (CP-7)

MuJoCo model generated from the same parameter files as the CAD (`cad/wheel_leg/wheel_leg.json`), so the sim and CAD can't drift apart. Evidence label: **Simulated**. All unknowns are in `testbed_model.SIM_ASSUMPTIONS` and copied into every result file.

```
python sim/testbed_model.py      # writes sim/out/testbed.xml, prints mass (1.055 kg)
python sim/scenarios.py         # all scenarios -> sim/out/scenarios.json + scenarios.png
python sim/leg_torque_screen.py # Calculated quasi-static torque screen (CP-6 input)
```

![scenarios](out/scenarios.png)

## Results v1 (2026-10-27)

| Scenario | Key result | Numerics |
|---|---|---|
| Synchronized transform (all feet together, 3 s) | Deck 75 → 146 mm, **tilt 0.1°**, knee peak about 0.21 N·m | Peaks vary >5% with half timestep (servo chatter); level/height resolved |
| Independent transform (one leg at a time, diagonal order) | **Tilt 15.8°**, knee peak 0.39 N·m, takes twice as long | Resolved |
| Drive straight 0.10 m/s | 0.1001 m/s, no drift | Resolved (hip peak noisy) |
| Turn in place μ = 0.3 / 0.6 / 0.9 | Effectiveness 0.70 / 0.51 / 0.36 of the no-slip ideal | μ = 0.3 resolved; 0.6 and 0.9 still change >5% at half step. **Not steady within 3 s** |
| Power cut in the raised pose | Deck drops 110 mm in 1.5 s | Resolved; assumes zero unpowered holding torque (CP-4 measures the real value) |

## What this means

- **I2 (transformation):** in this model, synchronized transformation needs about half the knee torque and stays level. Independent leg-by-leg raising tilts the body 16°. This is simulated support for an earlier project's synchronized-linkage choice (S1/S51), and the physical test is CP-9.
- **Turning:** more grip means *less* effective skid-steer turning (sideways scrub). This is the same mechanism as an earlier project's S46/S50 hold, at small scale. The friction value is an Assumption until CP-10 measures it.
- **I4 (latch):** without holding torque, the raised pose collapses. A mechanical latch (or measured servo friction, CP-4) is needed.

## Known limits (kept visible)

- Servo = ideal position loop with a torque cap (Assumption 1.0 N·m, kp 8 N·m/rad). Real MG946R dynamics, backlash and deadband are unknown until CP-4.
- Wheel = velocity actuator with 0.2 N·m cap (Assumption, N20 has no datasheet).
- Contact model is MuJoCo soft contact. Turning needs a 0.25 ms timestep (at 1 ms, μ = 0.3 turned the wrong way; D-007).
- Pending for CP-7 completion: one-leg sim vs bench comparison once CP-4 data exists.

