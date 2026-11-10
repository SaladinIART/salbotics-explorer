# Rover prototype build log (CP-9, D-021)

Fill this in while you build from the [manual](manual/README.md), then send it to Claude to record (CP-9).
Write what you **measured**, even when it is wrong: a wrong reading is how the manual gets fixed. Every
"Expected" is copied from the manual; CP-9 turns the Assumptions into Bench-tested numbers.

Builder: ______  Date: ______  Firmware commit: ______  Counts per wheel turn saved by `cal`: ______

## 1. Time per step

| Step | Manual's guess | Start | End | Minutes | What slowed you down |
|---|---|---|---|---:|---|
| Ch. 1 steps 1-3 (body) | 60 min | | | | |
| Ch. 2 steps 4-6 + wiring | 90 min | | | | |
| Ch. 2 power-up and firmware | (in the 90) | | | | |
| Ch. 3 tests and first drive | 45 min | | | | |

## 2. Chapter 1: chassis

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| Sits flat (paper under each wheel) | all 4 grip | | |
| Ground clearance, plate underside | 14 mm | | |
| Lowest point (bolt heads) | 10 mm | | |
| Track | 200 mm | | |
| Wheelbase | 150 mm | | |
| Wheels turn freely, same stiffness | yes | | |
| Mass, rolling chassis | 1.45 kg (1.30-1.60) | | |

## 3. Chapter 2: power-up

| # | Measure | Expected | Measured | Pass? |
|---:|---|---|---|---|
| 1 | VBAT to ground, no cells | rises above 1 kΩ | | |
| 2 | Cells; P+ to P- | 3.6-4.2 V each; 7.2-8.4 V | | |
| 3 | LM2596 output, ESP32 unplugged | set to 5.2 V | | |
| 4 | ESP32 5V pin | 4.8-4.9 V | | |
| 5 | ESP32 3V3 pin | 3.2-3.4 V | | |
| 6 | GPIO 1 | battery x 0.248 | | |
| | Console boot lines | `Salbotics rover base...`, `Battery: no battery (USB power only)` | | |
| | `status` volts vs multimeter | within 0.2 V | | |
| | Mass, finished base with cells | 2.29 kg (2.10-2.45) | | |

Things the CAD could not know (write what you found):

| Assumption | What you found |
|---|---|
| Encoder wire colours and labels | |
| Motor face thread depth (did M3 x 8 bottom out?) | |
| Battery holder hole positions | |
| LM2596 hole positions (standoffs or foam tape?) | |
| ESP32 board fixing (carrier, clamp?) | |
| Protection board needed a wake-up? | |
| Bolt lengths in the 800-piece set (count of M3 x 8, x 10) | |
| USB and battery on together: any heat, resets, PC warnings? | |

## 4. Chapter 3: encoders and self-test

| Check | Expected | Measured | Pass? |
|---|---|---|---|
| Hand turn, each wheel forward counts up, others stay 0 | fl / rl / fr / rr all up | | |
| `cal fl 10` result | about 1,496 per turn | | |
| `rr` after 10 hand turns | 10 x cal value, within 2 % | | |

Self-test: paste the full console output here (all 10 lines and the summary).

```
(paste)
```

## 5. First drive (compare with the CP-1 sizing)

| Command | Expected | Measured (3 tries) | Notes |
|---|---|---|---|
| `drive 50 0 2000` | 0.45-0.75 m (predicted 0.65 m) | | sideways drift: |
| `drive -50 0 2000` | about the same back | | |
| `drive 100 0 2000` | CP-1: top speed about 0.49 m/s at 7.2 V, so about 0.9 m | | |
| `drive 0 50 2000` | clockwise on the spot | | turns: |
| Enter during `drive 30 0 5000` | stops at once | | |
| `rc 40 0` once | stops after 0.3 s, `link lost` | | |
| 15° ramp, `drive 60 0 3000` (CP-1 worst case after the point turn) | climbs without stalling | | |
| Battery after 10 min of driving (`status`) | stays above 6.8 V | | |

## 6. Manual fixes

Every place the manual was wrong, unclear or missing a step:

| Chapter / section | What happened | Suggested fix |
|---|---|---|
| | | |

## 7. Photos

Take one photo per step from the same angle as the manual's picture, plus the wiring before the deck goes on.
They replace the CAD pictures in the manual later.
