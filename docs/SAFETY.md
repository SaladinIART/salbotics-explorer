# Safety checklist

Run before **every** powered session; write the result in that day's lab notebook.

1. PSU current limit set (Phase A: 3 A or less at 6 V; full robot: per the CP-8 power budget).
2. E-stop tested: pressing it removes all actuator power; releasing it does **not** restart motion by itself. Phase A bench: the E-stop cuts the 6 V actuator rail after the fuse; the firmware latches on the rail drop and needs `RESET` plus a new command (RailLossLatch, stop category 0).
3. Fuse fitted at the base station.
4. Workspace clear; robot on a stand or in a fenced area for first runs; tether not under feet.
5. Joint soft limits loaded (firmware prints the limit table at boot).
6. Hands away from legs while servos are powered; servos can pinch.
7. Batteries: LiPo/Li-ion rules apply (separate control and motor packs, D-025); charge only on a fireproof surface, never unattended.
8. Mains is never wired by us. Only certified adapters/PSUs.
9. After the session: power off at the PSU; note anything hot, smelly or loose.
10. Explorer 6: the hardware e-stop and RESET rules in D-042 and [product/rover/E6_SAFETY.md](../product/rover/E6_SAFETY.md) apply before any powered test.
