# Evidence labels

Same vocabulary as the an earlier project lab. Every published number carries exactly one label.

| Label | Meaning | Example |
|---|---|---|
| Assumption | Chosen or guessed; not derived | "mu = 0.6" before testing |
| Calculated | Derived by stated equations from stated inputs | Worst-case joint torque from mass and lever arm |
| Simulated | Output of a versioned simulation with stated parameters | MuJoCo turn-in-place result |
| Bench-tested | Measured on a Salbotics bench with a calibrated instrument | MG946R torque vs current |
| Physically validated | Measured on the complete robot under the stated test protocol | Transformation time over 20 cycles |

Rules:
- Keep failed and unresolved results.
- Set pass/fail criteria **before** running a test. Changing them later needs a `DECISIONS.md` entry.
- Every data folder has `metadata.json`: date, setup, instrument calibration reference, firmware commit, evidence label, operator.
- A passing software test proves code behaviour, not robot behaviour.
