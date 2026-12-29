# Explorer 6: spend a little, learn, then decide

The whole robot costs about RM 7,382 in parts (Estimate; a price was really seen for 47 % of it). Nobody should spend that on trust.
Each step below costs little, answers one question, and has a limit that was set **before** the test. Parts bought early stay in
use on the robot if they pass. Buying waits for the owner (D-040); **step 1 is released (owner, 2026-12-30, D-053)**, nothing else.

| Step | It answers | Parts and tools, RM | Go on if | If not |
|---|---|---|---|---|
| 0. Simulator with 3 to 5 students | does it teach? | 0 | most of them can restart it correctly after an e-stop, and say why the e-stop is the wrong first choice on a slope | change the lesson, not the robot |
| 1. [Tyre grip](BENCH_GRIP.md) | can it climb at all? | about 47, delivery not included | grip 0.65 or more on a dry kerb | lower the kerb, or other tyres |
| 2. [One wheel](BENCH_ONE_WHEEL.md) | motor, driver, encoder, heat, control program | about 575 more, 235 of it for measuring tools | the limits of stage 2 in [BENCH_2A_STAGES.md](BENCH_2A_STAGES.md) | another motor, before six are ordered |
| 3. Two quotes for the plates | can the 7 mm bend be made, and for how much? | 0 | a workshop says yes in writing | change the bend first ([E6_MAKE_OR_BUY.md](E6_MAKE_OR_BUY.md)) |
| 4. One steering corner | clamp, bearings, servo | not worked out | bench stage 3 | correct the corner, before four are made |
| 5. The whole robot | everything else | the rest of the 7,382 | steps 0 to 4 all passed | |

**Step 1 is done first (owner, 2026-12-30); step 0 has low priority for now.** Why step 0 still stands on the list: it is free and it is the purpose. Explorer 6 is a teaching robot. If the lessons do not teach, a
perfect robot does not help. If they do, the simulator already has a use, even if the robot is never built.

Step 2 is one motor (250), one driver (39), one Pico (16), about 35 of small parts (Assumption) and a multimeter, clamp meter, thermometer
and kitchen scale (235, Assumption). Sources: `rover2_bom.csv`, [E6_BENCH_KIT.md](E6_BENCH_KIT.md).

## The same money elsewhere

| Robot | Parts | Mass | Built by others |
|---|---|---|---|
| Explorer 6 | about US$1,800 (RM 7,382 at 4.10, Assumption) | 12.0 kg | **no** |
| [JPL Open Source Rover](https://github.com/nasa-jpl/open-source-rover) | about US$1,600 (its own page) | 11.3 kg | yes |
| [Sawppy](https://github.com/Roger-random/Sawppy_Rover) | under US$500, 3D printer not counted | | yes |
| [ExoMy](https://github.com/esa-prl/ExoMy) (ESA) | EUR 500 or less, 3D printer not counted | | yes |

Read on 2026-12-29. **If you only want a six-wheel rover, build one of those.** Explorer 6 is worth your time for something else: a stop
system that is taught, faults you can switch on, and the real control program running in a free simulator.
