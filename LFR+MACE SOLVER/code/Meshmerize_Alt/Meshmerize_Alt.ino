// MESHMERIZE - ALT (Nano, 30 mm white line on black, solid 40 cm white goal)
// Open this file and click Upload. Arduino builds the other tabs automatically.
// Robot.cpp contains setup(), loop(), line following and turns. Settings.h holds tuning.
// Check motorRPM in Settings.h before uploading (matched 6 V motors only).
// Replacement pair only, regulated 6 V. Keep wheels clear on a stand.
// Send m, then a or b for one raw channel at PWM 185 for 150 ms.
// If both turn freely, f tests the pair. x exits without saving wiring.
// Stop and disconnect power on buzzing without movement. Do not keep retrying.
// With wheels verified and floor clear, send j and wait at least 300 ms.
// Within 10 s send ONE command: f forward or u left pivot. D2 or x cancels.
// f uses PWM 245 for 85 ms then 185. u uses the dead-end stagger and pivot.
// Each j test stops at 300 ms. It cannot check actual rotation or save a route.
// D2 launch 245 up to 85 ms in MAIN, 170 in TRIAL. TRIAL restarts at 190 up to 80 ms.
// TRIAL brakes 50 ms on edge detection, then advances toward the axle
// at 118 (122 on a full bar). At normal junctions the first 100 ms of
// the 205 ms brake checks straight. Hold 140 ms after locking the line.
// Trial 90-degree pivot starts at 185 for 70 ms, then 160 with blind
// assist if bare floor persists, easing on incoming inner tips.
// U-turns ease to 145 at 390 ms and 135 on tape in the capture window.
// A late return restores 160 at 780 ms. Both centre tips must lock.
// A dead-end return gets up to 1400 ms of rotation in TRIAL, 1200 in replay.
// D3 open: trial 118 (122 probing). Replay 155 near mapped turns, 200 base, up to 255 on mapped straights.
// D3 grounded: steady trial 118, SAFE replay 122-165. Initial kick still applies.
// Wheel commands between 0 and 112 are sent as 112 or a brake (stall zone, see Settings.h).
// VM is the 2S pack directly (no buck). No voltage scaling (motorSupplyMv 6000):
// every PWM value is a fraction of the full battery.
// Test history and what each run taught: TESTS.md in this folder.
// Telemetry reports requested PWM before the 18 ms reversal limit.
// Send l at rest for the saved log. Stop code 14 = stuck (driven, sensors unchanged 3 s).
// Use the visualizer's Save .txt: it keeps the @ telemetry lines the console hides.
//
// With motor power disconnected, open Serial Monitor at 9600 baud and send p.
// The previous black-line ALT calibration and route are ignored.
// Tap D2 with ALL 8 over solid white, then tap again with ALL 8 over black.
// One blink = white sample, two blinks = black sample. Use the goal for full coverage.
// For an existing calibration, hold D2 for 3 seconds and release to recalibrate.
// Move the white strip from left to right. The 1s should move the same way.
// Start needs any of the 4 centre sensors on the line, outer pairs clear. Check with p.
// Centred example: Line L->R 00011000 error 0 READY
//
// Hold D2 for 5 seconds and release to clear the ALT route and calibration.
// ALT uses separate EEPROM records. Motor wiring settings are shared with Meshmerize.
// Optional D11 button to GND selects trial (slow blink) or main (steady) at rest.
// In TRIAL, put the bot at START and tap D2 once, including after a stop or reset.
// Leave power on until red lights and the built-in LED goes steady (MAIN).
// Return to START and tap D2 once to replay. A 5-second hold erases the route.
// Optional 'c' while stopped in TRIAL arms one unsaved mid-maze run. D2 starts it.
// Send ? while stationary for mode and the last recorded fault.
// Enable t Stream before a run. In MAIN, send v while stopped to resend
// the saved plan if the Bluetooth visualizer missed it at the finish.
// Optional m menu: raised-wheel checks only. Skip if motor_check a, b and f passed.
