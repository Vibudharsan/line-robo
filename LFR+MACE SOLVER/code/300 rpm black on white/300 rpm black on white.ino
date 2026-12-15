// MESHMERIZE - 300 RPM BLACK ON WHITE (Nano, 30 mm black tape on white tile)
// Open this file and click Upload. Arduino builds the other tabs automatically.
// Robot.cpp contains setup(), loop(), line following and turns. Settings.h holds tuning.
// Uses the proven 300 RPM Meshmerize logic adapted for black tape on white tile
// and full compatibility with Launch_Maze_Visualizer_Alt (--black-line).
//
// With motor power disconnected, open Serial Monitor at 9600 baud (or Launch_Maze_Visualizer_Alt) and send p.
// If calibration is needed, tap D2 once with ALL 8 over black tape, then once with ALL 8 on bare white tile.
// One blink = black tape sample, two blinks = white tile sample.
// For an existing calibration, hold D2 for 3 seconds and release to recalibrate.
// Move the black strip from left to right. The 1s should move the same way.
// Centred example: Line L->R 00011000 error 0 READY
//
// Hold D2 for 5 seconds and release to clear the route and calibration immediately.
// Uses separate ALT EEPROM records (624+). Motor wiring settings (360) are shared with Meshmerize.
// Optional D11 button to GND selects trial (slow blink) or main (steady) at rest.
// D2 alone starts or stops. After a successful trial, main is selected automatically.
// Send t before a run for live telemetry in Launch_Maze_Visualizer_Alt.
// In MAIN, send v while stationary to resend the saved plan if the visualizer missed it.
// Send ? while stationary for mode and the last recorded fault.
// Optional m menu: raised-wheel checks only. Skip if motor_check a, b and f passed.
