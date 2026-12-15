# Meshmerize_Alt — 1000 RPM test history

Logs and bot maps are copied into `test_history/` (same folder names as
`tests/`). Videos stay in `../../tests/...` (too large for the sketch folder).
The Arduino IDE ignores this file and that folder when compiling.

Robot: Nano + TB6612, 2S LiPo -> VM directly (buck removed Dec 15, faulty), N20 6 V "600-1000 RPM"
pair, 43.5 mm wheels. Wheels 125 mm outside-to-outside, 95 mm inside-to-inside
(~110 mm pivot track).

Telemetry line: `@state,mask,error,leftPWM,rightPWM,cm` (state 3 follow,
4 probe, 5 pivot, 6 parking). `J cm exits move`: move 0 straight, 1 right,
2 back, 3 left. PWM in telemetry is the *requested* value, before the stall-zone
mapping below.

## new motors (Dec 13-15, black tape on white, older Alt builds)

| Test | Junctions | How it ended |
|---|---|---|
| test 1 | 3 | Turn timeout (x4 attempts), start blocked |
| TEST 2 | 10 | Start blocked (centre A3/A4) x3, then ran |
| test 3 | 6 | Turn timeout (first attempt: loose motor) |
| test 4 | 8 | Turn timeout x3 |
| test 5 | 2 | Turn timeout, back, 1651 ms, mask 0 |
| test 6 | 3 | Turn timeout, left, 476 ms, mask 0 |
| test 7 | 2 | Line lost off side |
| test 8 | 4 | Turn timeout, left, 476 ms, mask 0 |
| test 9 | 4 | Turn timeout, left, 476 ms, mask 247 |
| test 10 | 2 / 4 | Line lost off side (probe) 146 ms |
| test 11 | 1 / 1 / 4 | Button stop; Turn timeout left 476 ms; Turn timeout back 1652 ms |
| test 12 | 12 | Line lost off side (follow) 855 ms |
| motor tests | – | Raised-wheel `m` menu / floor `j` checks, no run |

## final tests (Dec 15, white line on black mat, ALT build 19:32)

| Test | Result |
|---|---|
| test 1 | 10 junctions, Turn timeout left 512 ms mask 0 |
| test 2 | Short run mapped & saved (1 decision); long run 24 junctions, one map resync, Turn timeout right 556 ms mask 224 |
| test 3 | 9 junctions, Turn timeout left 512 ms mask 0 |
| test 4 | Dec 15 build, buck removed. Robot never moved, no motor sound in video, yet the log counted 105 cm and a 621 ms U-turn, then the HC-05 lost power. Motors got no power: wiring, not code. |
| test 5 | Wheels spin and scream when lifted, no motion on the ground. Logged 186 cm "driven" in place, then a U-turn timed out at 1402 ms without turning at all (seen=0). That build scaled every command to 6 V strength (pin PWM x0.75). Scaling removed after this test (`motorSupplyMv` 6000). Start blocked twice: robot placed off-centre (00001110). |
| test 6 | No scaling (full 2S). Moved: 29 cm, right turn locked in 401 ms. Then could not restart off the junction: 233 cm "driven" in place, stopped with Junction still covered (code 13, mask 191). Still screams on turns/kicks. Next build: mapping 125/128 (~400-500 RPM, user request), restart kick 35 -> 80 ms. |
| test 7 | 125/128 mapping build. 16 junctions, longest 1000 RPM run so far; stopped with Junction still covered after a 658 ms right turn. Start blocked 4x on near-centred placements (00001100, 00001000). Zig-zag line following, rough over-shooting turns, map loops / reset at #1. Causes: strict start gate; inside wheel snapping between 120 and brake (on/off steering); gains and pivot 195 tuned at 6 V, now 8 V. |
| test 8 | Smooth-steering build. 18 junctions, wobble much smaller. Overshoots every crossing then backs up; map loops, MAP RESET at #6; HC-05 lost link at the end. Cause: distance model (dutyMsPerCm 2700, deadband 75) measured on the 6 V buck; on ~8 V the junction creep ran 413 ms instead of ~228 ms (~6 cm past) and legs read ~45% short. Fixed: 2025 / 56. Dry restart kick 190 -> 170. |
| test 9 | Speed-model fix. Leg lengths now realistic (38/42/48/75 cm), crossings better. Robot leaves turns at an angle and drifts; some wobble; false junction 15 cm into a dead-end return (map reset at #4); left turn timed out at 461 ms with mask 128 = line already past the centre (overshoot). BLE drop = power switched off. Fixes: mid-turn assist kick 300 -> 620 ms, pivot 175 -> 160 (U-turn ease 160 -> 145), dry restart kick steers, kd 1900 -> 2600. |
| test 10 | Cleanest map yet: 8 junctions, no resets, dead-end return matched (60 cm x2). Left the right turn at #7 at an angle, lost the line 27 cm later (LineSearch err 110), lost it again at 73 cm, stop code 12. Two more videos without logs: random turn timeouts. Quarter turns take 325-447 ms at pivot 160 against a 460 ms limit. Fixes: quarterMaxMs 460 -> 560 (blank sweep/assist 650), edge brake 28 -> 50 ms, post-turn settle 95 -> 140 ms, dry 125/128 -> 118/122 (stall floor 112), dry steering limit 45 -> 55. |
| test 11 | Every junction and all 4 dead ends mapped consistently (all returns matched x2). Ended after a slow 553 ms left at #4 (came in weaving: 56 cm for a 46 cm leg): exited angled, 18 cm later mask 6 read as a side branch, probe straighten spin gave up at 146 ms (limit 145), stop 12. User: robot leaves 180s off track. Fixes: U-turn start 230/235/220 -> 195/185/185 in the dry run, one-wheel straighten after a turn 160 -> 135, probe straighten limit 145 -> 255 ms. |
| test 12 run 1 | FIRST COMPLETE 1000 RPM DRY RUN: 3 junctions, goal found, route saved (MAIN decisions=3, 9.6 s). One LineSearch (err 108) mid-straight at 45 cm, recovered. |
| test 12 run 2 | 8 junctions fine, then after the left at #7 the robot sat physically stuck at the mat edge by a cable (video). No encoders: leg grew to 255 cm, faked a dead end, U-turn, map reset, turn timeout. Fixes: stuck detector (same sensor picture 3 s while driven -> stop code 14), dry-run launch 245 -> 170 (both start paths). Telemetry @ lines exist but only in the visualizer's Save .txt export. |
| test 13 | 6 junctions, two map resets (#5, #4), then lost the line on a 109 cm straight (LineSearch err 112, stop 12). Video at 8 fps: +-30 deg heading swings at ~1-2 Hz on straights, robot speeding up on each swing. Causes: steering too strong for 118 forward (diff up to 110 on 8 V); each correction lifts the outside wheel only (inside held at 112) so speed surges; line search at 160 for 0.45 s swept past the line. Fixes: kp 66 -> 46 (kd 2600 kept), dry steer limit 55 -> 35, line search at 135 for 0.7 s + 0.55 s back. |
| test 14 | WORST: test 13 build (kp 46, limit 35) could not hold the line: line losses read as dead ends (J cm=11 exits=0), U-turns, shuttling, map resets, turn timeout, button stop. Turns 584-735 ms vs 300-470 before with the same turn settings -> battery running down. Fixes: test 13 steering + line search reverted to the test 12 build (goal reached). MAIN made to use the proven dry-run kicks (170/185) and steering (66/2600, limit 55) at moderate speed 150, 180 on straights (was 200/255, untested). Snapshot zips per build from here on in build/alt-dec15-1000rpm/. |
| test 15 | NO MOTION + scream, sensors read 11111111 on the mat, fake goal G cm=182 (robot never moved). Dry-run motor settings identical to tests 13-14 (which moved), supply scaling off. Follows test 14's slow turns -> battery flat / supply sagging (also drags the 5 V rail -> bad sensor readings). No code change: charge battery, check VM under load and motor wiring. |

## What the tests show

* 11 of the 17 runs above ended in **Turn timeout**, mostly with mask 0: the
  pivot simply had not reached the new line yet. 90-degree pivots that did lock
  took 214-768 ms at 195-235 PWM. For a 1000 RPM motor that is very slow and very
  variable, so the wheels are close to stall in a pivot.
* Audio of the 1000 RPM videos is dominated by broadband 200-550 Hz motor/gear
  noise. The 300 RPM final run shows the 976 Hz Timer0 PWM tone instead. So the
  "screaming" is the motors being loaded near stall at high duty, not the PWM tone.
* Final test 3 drove the inside wheel at 105-122 PWM while following. Below
  ~120, a loaded 1000 RPM N20 draws current without turning.

## Dec 15 change (this build)

* Stall zone: wheel commands between 0 and `motorRunPWM` (120) become 120, or
  a short brake if under 90. A wheel now either turns or is held, never buzzing.
* Steering: after test 7 the inside wheel never drops below 120. Both wheels are lifted instead,
  so wheel difference = 2 x correction (max 45 dry, 70 replay). Dry gains 82/2400 -> 66/1900.
* Start (test 7): any of the 4 centre sensors on the line, outer pairs clear. `p` uses the same rule.
* Pivot 195 -> 175 (test 7, 8 V pack). Short kicks stay 220-235.
* Dry run slower: follow 145 -> 135 -> 125 (test 6), probe/mapping 155 -> 140 -> 128. Turn creep 135 -> 125.
  Restart kick 35 -> 80 ms (trial) and 50 -> 80 ms (replay). Pivot torque unchanged.
* Replay faster: base 185 -> 200, mapped straights 245 -> 255 (`maxPWM` 255).
  D3 jumper to GND still gives SAFE replay (140-165).
* `motorSupplyMv`: 8000 for test 5 (commands scaled to 6 V strength), back to 6000
  (no scaling) after test 5. The robot could not move on the ground with scaling.

## Lessons from the reference 7-sensor bot (Downloads/Meshmerize.zip, Dec 16)

* Dry run is slow on purpose (100 PWM on a 5 V rail, ~2 V); only junction reads matter.
* Ramps speed up after turns/start instead of kicking; slows when off-centre.
* Junction creep (`j`, 130 ms) is tuned first: everything else depends on the wheels
  ending up on the crossing. Here that creep is computed from dutyMsPerCm, so the
  speed model must match the supply voltage.
* Pivots are closed-loop on the centre sensor and moderate (150 on 5 V) so a thin
  line is not swept past between reads.

## For the next runs

Save each run in `tests/final tests/test N/` with: logs (`t` on before `p`),
bot map, video, and a note saying which build was flashed. Then also copy the
`.txt`/`.png` into `test_history/final tests/`.
