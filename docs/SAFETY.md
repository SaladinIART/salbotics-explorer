# Safety checklist

Run before **every** powered session; write the result in that day's lab notebook.

1. Bench supply current limit set to the value in the bench step you are doing ([product/rover/BENCH_2A_STAGES.md](../product/rover/BENCH_2A_STAGES.md)).
2. E-stop tested: pressing it removes all actuator power; releasing it does **not** restart motion by itself. On Explorer 6 it cuts the motor power, and `reset` plus a new command are needed. **On a slope the robot then rolls** (hazard H10): nobody below it, and a safety rope on.
3. The 20 A fuse fitted on the drive board (Explorer 6: E6_SAFETY.md, H12).
4. Workspace clear; robot on a stand or in a fenced area for first runs; tether not under feet.
5. The start-up messages read: drive board, tilt sensor and `3 of 3` lasers found, no failed self-test.
6. Hands away from the wheels, the steering corners and the knees while powered; they can pinch.
7. Batteries: LiPo/Li-ion rules apply (separate control and motor packs, D-025); charge only on a fireproof surface, never unattended.
8. Mains is never wired by us. Only certified adapters/PSUs.
9. After the session: power off at the PSU; note anything hot, smelly or loose.
10. Explorer 6: the hardware e-stop and RESET rules in D-042 and [product/rover/E6_SAFETY.md](../product/rover/E6_SAFETY.md) apply before any powered test.
