// Rover default firmware (D-021 / D-023): the serial console, phone dashboard and safety stops, nothing else.
// Everything lives in the SalboticsRobot library (firmware/lib/SalboticsRobot, CP-P8); this is its smallest sketch.
// Build: pio run -e rover. Your own programs: see the library's examples/ folder.
#include <SalboticsRobot.h>

void setup() { robot.begin(); }

void loop() { robot.update(); }
