# Superseded: do not order

These files are the drive board **rev 1** layout (CP-R5, 2026-11-16). The rev 2 schematic (D-041, CP-V2a, 2026-12-02)
changed the board:

- the right knee gets its own driver channel (MDD3A 4 M2, from PCA9685 LED6 / LED7);
- the two knee pots are read on GPIO 28 / 29 (new plugs J29, J30 with series resistors and filters);
- the heartbeat LED moves to PCA9685 LED8;
- the knee home switch plug J22 is no longer connected (removed in CP-V2b).

The Gerbers, BOM and placement files here do not have these changes. The board is re-routed from `drive.py` and
`drive_layout.py` once the hardware hold (D-040) lifts; until then nothing here is to be uploaded to a PCB maker.
