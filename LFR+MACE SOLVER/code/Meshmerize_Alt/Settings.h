#pragma once
#include <stdint.h>

// Logical channel 0 is on the robot's left, looking forward.
constexpr bool reverseArray = true;
// Factory defaults match motor_check: A left, B right. The stationary 'm'
// wheel check can override both directions and the A/B assignment in EEPROM.
constexpr int leftSign = 1, rightSign = 1;

// ALT track has a 40 cm solid white square. Keep Test 4 speeds independent
// of the goal depth. Set true only for the shallow 9 cm practice goal.
constexpr bool shortPracticeBox = false;

// 1000 selects the replacement 6 V pair sold as 600-1000 RPM. Set 300
// for the original pair. Neither setting measures the actual motor RPM.
constexpr uint16_t motorRPM = 1000;
static_assert(motorRPM == 300 || motorRPM == 1000, "Choose a matched 300 or 1000 RPM pair");
// Physical PWM throughout. Test 1 had no tape left at pivot entry with the
// old 841 ms approach. Keep the loaded launch and give PD full steering range.
constexpr bool replacement = motorRPM == 1000;
// Use the original 300 RPM final-run duty values with replacement-specific timing.
// These are duty requests, not RPM targets. A stalled wheel needs inspection.
constexpr int benchPWM = replacement ? 185 : 120;
constexpr int forwardStartPWM = replacement ? 245 : 120;
constexpr int launchPWM = replacement ? 170 : 120;
// 6 V trial profile. Short starting pulses are separate from the PD limit.
// No current or wheel-speed feedback. Verify the starts on the floor.
constexpr int startPWM = replacement ? 235 : launchPWM;
// Test 6: 35 ms could not restart a stopped robot on the ground. 80 ms kicks.
constexpr unsigned startPulseMs = 85, exitPulseMs = 80, trialExitPulseMs = 80;
// Final Test 2. Use one rolling speed for mapping, even during steering.
// First stop the drive on confirmed edge detection. Resume at crawl
// duty to bring the axle under the junction, then brake again to read it.
// Test 10: brake harder on the first sight of a junction (8 V carries more momentum).
constexpr unsigned edgeBrakeMs = 50;
constexpr int trialExitPWM = 170;  // test 8: dry restart kick, 190 overpushed on the 8 V pack
// Test 6 (user): map at ~400-500 RPM, i.e. ~49-50% duty on the 2S pack.
// Turns and start kicks keep their torque: lower and the robot cannot move.
// Test 10: ~15% slower again (effective drive 69 -> 62 above the 56 deadband).
constexpr int trialFollowPWM = 118, reducedTrialPWM = 118, mappingPWM = 122;
constexpr int trialWheelTarget = 118; // creep on incoming tips
constexpr int learnPWM = replacement ? trialFollowPWM : 135, learnStraightPWM = replacement ? trialFollowPWM : 150;
// Without valid leg distances, keep replay at base duty.
// Test 14: MAIN untested on 1000 RPM; 200-255 on 8 V is ~2x anything that worked.
// Start moderate: 150 near turns, 180 on mapped straights. Raise once it finishes.
constexpr int replayPWM = replacement ? 150 : 185, replayStraightPWM = replacement ? replayPWM : 245;
// Test 7: 195 was tuned at 6 V; on the 8 V pack turns overshoot. Short kicks keep 220-235.
constexpr int probePWM = replacement ? mappingPWM : 130, pivotPWM = replacement ? 160 : 170; // test 9: 175 -> 160
constexpr int parkPWM = replacement ? mappingPWM : 160, maxPWM = 255;
static_assert(benchPWM <= maxPWM && forwardStartPWM <= maxPWM && maxPWM <= 255, "Invalid drive range");

// Full replay speed requires a mapped route. D3 keeps baseline speed.
constexpr bool useSpeedProfile = true;
constexpr int trialCruisePWM = replacement ? trialFollowPWM : 195;
constexpr int replayCruisePWM = replacement ? 180 : 250;  // MAIN: mapped straights (test 14)
constexpr unsigned cruiseDelayMs = 220, cruiseRampMs = 180;
// Trial probes use trialFollowPWM on side exits and mappingPWM on a full bar.
constexpr int turnApproachPWM = replacement ? probePWM : 200;
constexpr int turnBoostPWM = replacement ? pivotPWM : 220;
constexpr unsigned turnBoostMs = 300;
constexpr int centeredApproachPWM = replacement ? 155 : 205;
constexpr uint8_t approachBrakeMm = 15;

constexpr unsigned tickMs = 2, settleMs = replacement ? 8 : 12, straightRampMs = replacement ? 155 : 110;
constexpr bool fastAdcPrescaler = true;                 // 500 kHz ADC clock on AVR (~26 us/read)
constexpr bool useShortBrake = true;                    // TB6612 active brake (IN1=IN2=HIGH) on zero drive
constexpr int minContrast = 25;                         // minimum white/black ADC span per sensor
constexpr uint8_t lineOn = 145, lineOff = 120;          // black floor = 0, white line = 255
// Test 7: 8 V battery makes each PWM step ~1/3 stronger than the 6 V tuning. Dry gains -20%.
// Test 9: damping raised toward the reference bot's D:P balance (~1:1).
// Test 14: the test 13 try (kp 46, limit 35) could not hold the line: fake dead
// ends and shuttling. Back to the test 12 values that reached the goal.
constexpr int proportionalPWM = replacement ? 66 : 95, derivativePWMms = replacement ? 2600 : 560;          // dry run
constexpr int replayProportionalPWM = replacement ? 66 : 95, replayDerivativePWMms = replacement ? 2600 : 560; // test 14: = dry // replay: tune separately
constexpr uint8_t valueFloor = 20;                      // ignore faint reflections in the line position
constexpr uint8_t straightMissTicks = 3;                // a spike and its rebound both read unsteady
constexpr int minFollowPWM = replacement ? 105 : 80;    // keep both wheels moving under PD steering
// Stall zone (Dec 15). A loaded 1000 RPM N20 does not turn below ~120 PWM:
// it draws current and whines ("screams") instead. Any wheel command between
// 0 and motorRunPWM is sent as motorRunPWM (from 3/4 of it) or as a short
// brake (below that). Requests at or above motorRunPWM are unchanged.
// Measure on the floor: lowest PWM that keeps a rolling wheel turning.
constexpr int motorRunPWM = replacement ? 112 : 0;  // test 10: 120 -> 112, robot rolls at 118+
// Test 7: braking the inside wheel made steering on/off (flicker, zig-zag).
// Now the inside wheel never drops below motorRunPWM: both wheels are lifted
// instead, keeping the wheel difference (2 x correction) smooth.
// MAIN uses the same proven steering as the dry run (test 14).
constexpr int steerLimitPWM = 55, replaySteerLimitPWM = 55; // max correction per wheel
// Motor rail (Dec 15, final test 4): the buck is gone, VM is the 2S pack
// directly (7.4-8.4 V). All timings were tuned at 6 V, so every command is
// scaled by 6000/motorSupplyMv to keep the dry run, turns, probing and
// start kicks at their 6 V strength. Only MAIN line following (replay,
// Follow state) gets the full battery: 255 there = the whole 2S pack.
// Set 6000 if a working 6 V buck goes back on VM.
constexpr uint16_t motorSupplyMv = 6000;  // test 5: no scaling, full battery everywhere (user: motors tolerate 2S)
constexpr uint16_t supplyScale = uint16_t(256UL*6000/motorSupplyMv);
static_assert(motorSupplyMv >= 6000 && motorSupplyMv <= 8400, "VM 6.0-8.4 V only");
static_assert(motorRunPWM <= trialWheelTarget && motorRunPWM+2*steerLimitPWM <= startPWM,
              "Check stall-zone settings");
static_assert(minFollowPWM <= trialWheelTarget && trialWheelTarget <= reducedTrialPWM &&
              reducedTrialPWM <= trialFollowPWM, "Check loaded trial duties");
static_assert(minFollowPWM > 0 && minFollowPWM <= learnPWM && minFollowPWM <= replayPWM && launchPWM <= maxPWM,
              "The inside wheel needs a positive forward duty");

// Initial floor estimate only. At 155 PWM assume ~30 cm/s, then refine
// the axle arrival on each clean 30 mm crossing. No wheel encoders.
// Test 8: the 2700 / 75 model was measured on the 6 V buck. On the 2S pack
// (~8 V) each PWM step drives ~8/6 faster, so the junction creep ran ~413 ms
// instead of ~228 ms at 128 (axle ~6 cm past the crossing, then backing up)
// and every mapped leg read ~45% short (loops, map resets). Same model in
// 8 V PWM units: 2700*6/8 and 75*6/8. All crossing/creep timings derive from it.
constexpr uint16_t dutyMsPerCm = replacement ? 2025 : 13500;
constexpr uint8_t motorDeadbandPWM = replacement ? 56 : 0;
constexpr uint8_t sensorLeadMm = 66, lineWidthMm = 30;
constexpr uint16_t probeDuty = probePWM-motorDeadbandPWM;
constexpr unsigned probeMs = (uint32_t(sensorLeadMm+lineWidthMm/2)*dutyMsPerCm+5*probeDuty)/(10*probeDuty);
constexpr uint16_t approachDuty = turnApproachPWM-motorDeadbandPWM;
constexpr unsigned approachMs = (uint32_t(sensorLeadMm+lineWidthMm/2)*dutyMsPerCm+5*approachDuty)/(10*approachDuty);
constexpr uint32_t approachBrakeDuty = uint32_t(approachBrakeMm)*dutyMsPerCm/10;
// Keep rolling as the bar sweeps slightly left, right and back to centre.
// The three steering pulses have equal net heading and constant mean duty.
constexpr unsigned stripMs = (uint32_t(lineWidthMm)*dutyMsPerCm/10 + probeDuty/2)/probeDuty;
// A new arm contradicting a known through junction needs a continuous
// full-width crossing, not just a few frames as the returning stripe drifts.
constexpr unsigned returnCrossMs = stripMs*2/3;
// A known through T can take several strip times under load. Bound
// both the whole crossing and the roll after the bar starts to clear.
constexpr unsigned slowBarMs = stripMs*3/2;
constexpr unsigned returnRollMs = probeMs+stripMs;
constexpr unsigned returnLimitMs = 3*probeMs;
constexpr unsigned verifyAfterMs=replacement ? stripMs : 135, sweepMs=replacement ? 20 : 45;
// One short attempt to clear both edges of a lingering partial bar.
constexpr unsigned clearBarMs = 180;
constexpr int sweepPWM=replacement ? 15 : 25;
static_assert(trialFollowPWM+sweepPWM<=maxPWM && probePWM-sweepPWM>=minFollowPWM && probePWM+sweepPWM<=maxPWM, "Forward sweep only");
// Bring the axle closer to the tip so the array has room to see the
// return line before it reaches the junction on a short spur.
constexpr uint8_t deadEndCm = 4;
constexpr unsigned lineRecoveryMs = replacement ? 55 : 95;                 // steer toward the last sighting first,
constexpr unsigned lineSearchMs = replacement ? 450 : 1150;                 // then pivot that way before giving up
constexpr unsigned quarterMinMs = replacement ? 150 : 435, backMinMs = replacement ? 350 : 895, turnTimeoutMs = 4500;
// Test 10: quarter turns now take 325-450 ms at pivot 160; 460 caused random timeouts.
constexpr unsigned quarterMaxMs = replacement ? 560 : 1050, backMaxMs = replacement ? 960 : 2100;
// Loaded 90-deg and 180-deg pivots need ample torque and time headroom on the track.
// Test 9: the 300 ms assist kick (220) landed just before the line on 8 V and
// threw the turn past it. Now only a genuinely stuck turn (620 ms) gets it.
constexpr unsigned blankSweepMs = 650, quarterAssistMs = 650;
constexpr unsigned quarterGraceMs = replacement ? 180 : 0;
// Test 2 stopped at 556 ms with 128 -> 224 arriving on the correct
// flank. Only a visible incoming stripe may extend the trial window.
constexpr unsigned trialQuarterGraceMs = 260, trialPivotPulseMs = 70;
// Test 4: extra time only for a close centre tip or a single-exit
// dead end. The final allowance still requires a near-centre tip.
constexpr unsigned centreGraceMs = replacement ? 80 : 0;
constexpr unsigned deadEndTurnMaxMs = replacement ? 1200 : backMaxMs;
// Start one wheel against the braked wheel before counter-rotation,
// then ease off before the expected return stripe. Restore normal torque
// for a slow or heavily loaded pivot, keeping the same hard timeout.
constexpr unsigned staggerMs = 40, deadEndKickMs = 165, backEaseMs = 390;
constexpr unsigned backRestoreMs = 780;
constexpr int backEasePWM = 145;  // test 9: must stay below pivotPWM
constexpr unsigned cornerRecoveryMs = 200;
constexpr unsigned stuckMs = 3000; // test 12: same sensor picture while driven = stuck, stop (code 14)
static_assert(!replacement || (blankSweepMs>=quarterMaxMs &&
              blankSweepMs<=quarterMaxMs+quarterGraceMs &&
              quarterMaxMs+trialQuarterGraceMs+centreGraceMs<backMaxMs),
              "Bound the blind sweep before the final centre grace");
// Test 11: U-turns started at 230/235/220 for 165 ms; on 8 V that spun past
// the returning line. Softer start, and the dry run skips the 235 pulse.
constexpr int deadEndKickPWM = 185, staggerPWM = 195;
constexpr int recenterPWM = 135; // test 11: one-wheel straighten after a dry turn (was pivotPWM)
static_assert(!replacement || (deadEndKickMs < backMinMs && backMinMs < backEaseMs &&
              backEaseMs < backRestoreMs && backRestoreMs < backMaxMs && backEasePWM < pivotPWM && deadEndKickPWM <= maxPWM &&
              staggerPWM <= maxPWM), "Check dead-end turn limits");
// Allow enough time for loaded wheels to swing an outer tip back to centre.
constexpr unsigned probeRecenterMs = 255, probeCentreGraceMs = 85; // test 11: 145 gave up at 146 ms
static_assert(probeRecenterMs + probeCentreGraceMs < backMinMs, "Bound junction correction");
// Arrest residual spin before accelerating off a newly acquired stripe.
// The blank interval starts only once the wheels are driven forward again.
constexpr unsigned pivotBrakeMs = 95; // replay, before and after the spin
// At rest, keep sampling and honour the stop button. Neither pause counts
// as rotation or forward motion. Dead ends have only one outgoing line.
// A normal trial junction spends the first 100 ms of the 205 ms brake
// sampling the exit at rest. At a dead end the entire brake precedes spin.
constexpr unsigned junctionPauseMs = 100, trialBeforeMs = 205, trialAfterMs = 140; // test 10: let the spin settle before driving off
static_assert(junctionPauseMs < trialBeforeMs, "Leave a brake interval before rotation");
constexpr unsigned trialDeadEndMaxMs = replacement ? 1400 : deadEndTurnMaxMs;
static_assert(trialDeadEndMaxMs >= deadEndTurnMaxMs && trialDeadEndMaxMs < turnTimeoutMs,
              "Keep the trial U-turn bounded");
// Allow for residual roll after the command to brake. The longer trial
// pause absorbs that roll before applying reverse torque.
constexpr unsigned approachLeadMs = replacement ? 105 : 0, replayLeadMs = 95;
static_assert(trialExitPulseMs <= exitPulseMs && exitPulseMs <= startPulseMs && replayLeadMs < probeMs*2UL/3,
              "Allow for a short crossing and a steered exit");
static_assert(!replacement || (startPWM <= maxPWM && startPWM >= launchPWM && startPWM >= pivotPWM &&
              staggerMs + startPulseMs < deadEndKickMs && 18 + startPulseMs < quarterMinMs),
              "Breakaway must finish before lock");
constexpr unsigned postTurnBlankMs = replacement ? 85 : 110;
constexpr unsigned trialExitBlankMs = 115, exitClearMs = 250, exitDriftMs = 360;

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
constexpr uint8_t lookAheadBrakingCm = replacement ? 22 : 14;              // slow toward replayPWM before planned turns
constexpr uint8_t approachLimitCm = replacement ? 16 : 10;
static_assert(trialCruisePWM >= learnStraightPWM && trialCruisePWM <= maxPWM &&
              replayCruisePWM >= replayStraightPWM && replayCruisePWM <= maxPWM &&
              cruiseDelayMs >= straightRampMs && cruiseRampMs > 0, "Check cruise settings");
static_assert(turnApproachPWM >= probePWM && turnApproachPWM+sweepPWM <= maxPWM &&
              turnBoostPWM <= maxPWM && (replacement || turnBoostMs + 100 < quarterMinMs) &&
              centeredApproachPWM >= (replacement ? probePWM : replayPWM) && centeredApproachPWM <= replayCruisePWM &&
              approachLimitCm < lookAheadBrakingCm, "Check turn settings");

// The axle is behind the optical bar when the first side exit is seen.
// Accumulate effective forward PWM * milliseconds between axle positions.
// motorDeadbandPWM approximates the moving speed intercept, not the start duty.
constexpr unsigned deadEndMs = (uint32_t(deadEndCm)*dutyMsPerCm + probeDuty - 1)/probeDuty;
constexpr unsigned startLossMs = replacement ? 75 : 175; // do not extend the launch guard when tuning dead ends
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
// Hold >= wipeHoldMs: recalibrate and forget the route (new maze).
// A trial tap always means START unless 'c' explicitly armed a checkpoint.
constexpr uint16_t recalHoldMs = 3000, wipeHoldMs = 5000;
constexpr uint8_t movingButtonMs = 45, cornerWindowMs = 120;
constexpr uint16_t faultBlinkMs = 2000;                 // fault flicker, then show what the next tap does
constexpr uint16_t startDelayMs = 200;                  // hand clear of the bot before it moves
constexpr uint8_t startLineSamples = 4;                 // consecutive centred frames before motor enable
constexpr uint16_t launchStraightMs = replacement ? 65 : 40;               // start both motors equally while centred
constexpr uint16_t startGuardMs = 250;                  // stop on early line loss instead of pivoting
static_assert(launchStraightMs <= postTurnBlankMs, "Keep junction sensing available after launch");

// Jumpers to GND, read at every start, so behaviour can change without reflashing
// (code changes after deposit are not allowed). Open = normal.
constexpr uint8_t safeJumperPin = 3;                    // SAFE: no arc turns, slower replay
constexpr int safeReplayPWM = replacement ? mappingPWM : 150, safeReplayStraightPWM = replacement ? 165 : 190;
static_assert(minFollowPWM <= safeReplayPWM, "Check SAFE steering duty");
constexpr uint8_t modeButton=11; // Optional normally open momentary button to GND, never starts motion.
constexpr bool practiceExploreAfterFinish=false; // Bench builds only. Keep false for competition.
// Explore-after-finish: when the box is first reached, the route is saved, then the bot
// backs out and explores only exits that could still shorten it, heading back to the
// box once nothing useful is left or dryBudgetMs would be exceeded. Ask the organisers
// whether leaving the box is allowed before using it.
constexpr uint32_t dryBudgetMs = 150000UL;
constexpr uint8_t learnCsPerCm = replacement ? 4 : 3, replayCsPerCm = 2;  // centiseconds/cm for explore & replay planning
// Axle: 125 mm wheel outside-to-outside, 95 mm inside-to-inside, 43.5 mm wheels.
// Planning model only (no encoders). Sensor feedback ends turns.
constexpr uint16_t wheelOuterMm = 125, wheelInnerMm = 95;
constexpr uint16_t pivotTrackTenthsMm = 5 * (wheelOuterMm + wheelInnerMm); // 110.0 mm
constexpr uint8_t quarterTurnCs = 22, aboutTurnCs = 42; // added pivot/acquisition cost
constexpr bool preferShortestDistance = true;           // official shortest-path points
constexpr uint32_t dryPracticeTargetMs = 120000UL;      // timing report, no cutoff
