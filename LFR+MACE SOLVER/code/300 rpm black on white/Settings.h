#pragma once
#include <stdint.h>

// Logical channel 0 is on the robot's left, looking forward.
constexpr bool reverseArray = true;
// Factory defaults match motor_check: A left, B right. The stationary 'm'
// wheel check can override both directions and the A/B assignment in EEPROM.
constexpr int leftSign = 1, rightSign = 1;

// Default to the 40 cm solid black goal on the ALT black-on-white tile track.
// Comment out MESH_LARGE_GOAL for a shallow 9 cm practice goal.
#define MESH_LARGE_GOAL
#ifdef MESH_LARGE_GOAL
constexpr bool shortPracticeBox = false;
#else
constexpr bool shortPracticeBox = true;
#endif

// Speeds (0..255). Tuned for 6 V 300 RPM N20 motors with 43.5 mm wheels.
constexpr int launchPWM = 120;                          // same initial duty as motor_check 'f'
constexpr int learnPWM = 135, replayPWM = 185, probePWM = 130, pivotPWM = 170;
constexpr int learnStraightPWM = shortPracticeBox ? 150 : 185;
constexpr int replayStraightPWM = 245, parkPWM = 160, maxPWM = 255;

constexpr unsigned tickMs = 2, settleMs = 12, straightRampMs = 110;
constexpr bool fastAdcPrescaler = true;                 // 500 kHz ADC clock on AVR (~26 us/read)
constexpr bool useShortBrake = true;                    // TB6612 active brake (IN1=IN2=HIGH) on zero drive
constexpr int minContrast = 55;                         // minimum white/black ADC span per sensor
constexpr uint8_t lineOn = 145, lineOff = 120;          // white tile = 0, black tape = 255
constexpr int proportionalPWM = 95, derivativePWMms = 560;          // dry run
constexpr int replayProportionalPWM = 95, replayDerivativePWMms = 560; // replay: tune separately
constexpr uint8_t valueFloor = 20;                      // ignore faint reflections in the line position
constexpr uint8_t straightMissTicks = 3;                // a spike and its rebound both read unsteady
constexpr int minFollowPWM = 80;                        // keep both wheels forward under PD steering
static_assert(minFollowPWM > 0 && minFollowPWM <= launchPWM && launchPWM <= learnPWM && launchPWM <= replayPWM,
              "The inside wheel needs a positive forward duty");

// Estimate from the Test 3 approach. A normal crossing also gives a local
// speed observation. Use the fixed estimate when the tape edges are unclear.
constexpr uint16_t dutyMsPerCm = 13500;
constexpr uint8_t motorDeadbandPWM = 0;
constexpr uint8_t sensorLeadMm = 66, lineWidthMm = 30;
constexpr uint16_t probeDuty = probePWM-motorDeadbandPWM;
constexpr unsigned probeMs = (uint32_t(sensorLeadMm+lineWidthMm/2)*dutyMsPerCm+5*probeDuty)/(10*probeDuty);
// Keep rolling as the bar sweeps slightly left, right and back to centre.
// The three steering pulses have equal net heading and constant mean duty.
constexpr unsigned verifyAfterMs=135, sweepMs=45;
constexpr int sweepPWM=25;
static_assert(probePWM-sweepPWM>=minFollowPWM && probePWM+sweepPWM<=maxPWM, "Forward sweep only");
// Bring the axle closer to the tip so the array has room to see the
// return line before it reaches the junction on a short spur.
constexpr uint8_t deadEndCm = 4;
constexpr unsigned lineRecoveryMs = 95;                 // steer toward the last sighting first,
constexpr unsigned lineSearchMs = 1150;                 // then pivot that way before giving up
constexpr unsigned quarterMinMs = 435, backMinMs = 895, turnTimeoutMs = 4500;
constexpr unsigned quarterMaxMs = 1050, backMaxMs = 2100;
constexpr unsigned postTurnBlankMs = 110;

// Replay arc-turn and look-ahead profiling (preserves momentum around 90 deg corners).
constexpr bool useArcTurns = false; // Enable only after verifying the loaded wheel speeds.
// Side sensors see the branch edge with the axle ~81 mm before the junction centre.
// The 235/-15 arc has a ~49 mm axle radius, so start it ~32 mm later; the axle then
// leaves the arc ~5 cm along the new corridor. Measured by distance, not time, so
// T, + and one-sided junctions behave alike.
constexpr uint8_t arcStartMm = 32, arcExitCm = 5;
constexpr unsigned arcMinMs = 225;
constexpr int arcApproachPWM = 145, arcOuterPWM = 235, arcInnerPWM = -15;
// A straight replay pass is confirmed with the axle ~5 cm before the junction centre.
constexpr uint8_t straightPassLagCm = 5;
constexpr bool useLookAhead = true;
constexpr uint8_t lookAheadBrakingCm = 14;              // slow toward replayPWM before planned turns

// The axle is behind the optical bar when the first side exit is seen.
// Accumulate effective forward PWM * milliseconds between axle positions.
// Set motorDeadbandPWM after measuring stall/start PWM under load (0 = ideal linear model).
constexpr unsigned deadEndMs = (uint32_t(deadEndCm)*dutyMsPerCm + probeDuty - 1)/probeDuty;
constexpr unsigned startLossMs = 175; // do not extend the launch guard when tuning dead ends
// 9 cm practice goal fits the axle and sensors only. Set false for a 40 cm
// square where the entire deck must enter. Both start with a width check.
constexpr uint8_t finishTravelCm = shortPracticeBox ? 8 : 20;
// The first part of the approach runs at probePWM. Only count time actually
// driving at parkPWM after confirmation, including when a route save intervenes.
static_assert(probePWM > motorDeadbandPWM && parkPWM > motorDeadbandPWM, "Check drive calibration");
constexpr uint32_t finishDuty = uint32_t(finishTravelCm)*dutyMsPerCm;
constexpr uint8_t boxVerifyCm = shortPracticeBox ? 5 : 10;
constexpr uint32_t confirmDuty = uint32_t(boxVerifyCm)*dutyMsPerCm;
constexpr uint16_t finishMs = (confirmDuty+probePWM-motorDeadbandPWM-1)/(probePWM-motorDeadbandPWM); // nominal probe time
constexpr uint16_t parkDuty = parkPWM-motorDeadbandPWM;
constexpr uint32_t parkMs = finishDuty > confirmDuty ? (finishDuty-confirmDuty+parkDuty-1)/parkDuty : 0;
constexpr uint32_t finishTravelMs = finishMs+parkMs;
constexpr uint8_t nearJunctionCm = 4;                   // base loop-closure tolerance
// Dead-reckoning error assumed per cm travelled. Loop closure tolerates this much
// error over the loop being closed (mapped distance back + new corridor), up to maxMatchCm.
constexpr uint8_t odometryDriftPct = 10, maxMatchCm = 20;
constexpr uint8_t unseenEntryPenaltyCm = 3;             // per exit that differs between two visits

// Button gestures (stationary bot). Hold >= recalHoldMs: recalibrate, keep the route.
// Hold >= wipeHoldMs: recalibrate and forget the route (new maze). After an interrupted
// dry run, a double tap within doubleTapMs means "placed at START".
constexpr uint16_t recalHoldMs = 3000, wipeHoldMs = 5000, doubleTapMs = 500;
constexpr uint8_t movingButtonMs = 45, cornerWindowMs = 120;
constexpr uint16_t faultBlinkMs = 2000;                 // fault flicker, then show what the next tap does
constexpr uint16_t startDelayMs = 200;                  // hand clear of the bot before it moves
constexpr uint8_t startLineSamples = 4;                 // consecutive centred frames before motor enable
constexpr uint16_t launchStraightMs = 40;               // start both motors equally while centred
constexpr uint16_t startGuardMs = 250;                  // stop on early line loss instead of pivoting
static_assert(launchStraightMs <= postTurnBlankMs, "Keep junction sensing available after launch");

// Jumpers to GND, read at every start, so behaviour can change without reflashing
// (code changes after deposit are not allowed). Open = normal.
constexpr uint8_t safeJumperPin = 3;                    // SAFE: no arc turns, slower replay
constexpr int safeReplayPWM = 150, safeReplayStraightPWM = 190;
static_assert(launchPWM <= safeReplayPWM, "Check SAFE steering duty");
constexpr uint8_t modeButton=11; // Optional normally open momentary button to GND, never starts motion.
constexpr bool practiceExploreAfterFinish=false; // Bench builds only. Keep false for competition.
// Explore-after-finish: when the box is first reached, the route is saved, then the bot
// backs out and explores only exits that could still shorten it, heading back to the
// box once nothing useful is left or dryBudgetMs would be exceeded. Ask the organisers
// whether leaving the box is allowed before using it.
constexpr uint32_t dryBudgetMs = 150000UL;
constexpr uint8_t learnCsPerCm = 3, replayCsPerCm = 2;  // centiseconds/cm for explore & replay planning
// Distance between the two wheel contact patches. Only used to guess how long a
// quarter pivot takes before the first one has been timed on the floor.
constexpr uint8_t pivotTrackMm = 112;
constexpr uint8_t quarterTurnCs = 22, aboutTurnCs = 42; // added pivot/acquisition cost
constexpr bool preferShortestDistance = true;           // official shortest-path points
constexpr uint32_t dryPracticeTargetMs = 120000UL;      // timing report, no cutoff
