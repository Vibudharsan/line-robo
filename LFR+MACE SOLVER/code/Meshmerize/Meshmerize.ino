// MESHMERIZE - MAIN ROBOT PROGRAM (Nano, white line on black)
// Open this file and click Upload. Arduino builds the other tabs automatically.
// Robot.cpp contains setup(), loop(), line following and turns. Settings.h holds tuning.
//
// With motor power disconnected, open Serial Monitor at 9600 baud and send p.
// If calibration is needed, tap D2 once over all white, then once over all black.
// For an existing calibration, hold D2 for 3 seconds and release to recalibrate.
// Move the white strip from left to right. The 1s should move the same way.
// Centred example: Line L->R 00011000 error 0 READY
//
// Hold D2 for 5 seconds and release to clear the route and calibration immediately.
// Optional D11 button to GND selects trial (slow blink) or main (steady) at rest.
// D2 alone starts or stops. After a successful trial, main is selected automatically.
// Send ? while stationary for mode and the last recorded fault.
// Optional m menu: raised-wheel checks only. Skip if motor_check a, b and f passed.
