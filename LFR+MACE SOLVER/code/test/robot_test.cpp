#include <cassert>
#include <cstdio>
#include "../Meshmerize/Robot.cpp"

uint32_t forwardPwmMs;
void advance(unsigned ms) {
  while(ms--) {
    if (digital[standby]) {
      int left = (digital[7]-digital[8])*pwm[5]*leftSign;
      int right = (digital[9]-digital[10])*pwm[6]*rightSign;
      if (left+right>0) forwardPwmMs+=(left+right)/2;
    }
    ++clockMs;
    loop();
  }
}
void surface(uint8_t mask) {
  for(unsigned i=0;i<8;++i) adc[inputPins[reverseArray ? 7-i : i]]=(mask&(1u<<i))?100:900;
}
// Junctions and the finish are ignored for postTurnBlankMs after a start or turn.
void clearBlanking() {
  if (state==Follow && clockMs-stateAt<postTurnBlankMs) {
    surface(0x18); advance(postTurnBlankMs-(clockMs-stateAt));
  }
  // On replay, look-ahead also ignores junctions over the first part of a known leg.
  if (state==Follow && replay && useLookAhead && legCmValid && stepIndex<CourseMap::capacity) {
    uint32_t blankCm=std::min<uint32_t>(uint32_t(legCm[stepIndex])*2/5,8);
    surface(0x18);
    for (unsigned ms=0; legDutyMs<int32_t(blankCm*dutyMsPerCm); ++ms) { assert(ms<2000); advance(1); }
  }
}
void finishOnSquare() {
  clearBlanking();
  surface(0xff);
  advance(finishMs+30);
  assert(state==Parking && !digital[red] && digital[standby]);
  advance(finishTravelMs);
}
// A start tap takes effect startDelayMs after release; waiting here keeps the
// rest of the tests independent of that delay.
void tap(unsigned duration=40) {
  digital[button]=LOW; advance(duration); digital[button]=HIGH; advance(30+startDelayMs);
}
void passJunction(uint8_t incoming,uint8_t outgoing) {
  clearBlanking();
  surface(incoming); advance(25);
  assert(state==Probe);
  surface(outgoing); advance(probeMs);
}
void takeTurn() {
  assert(state==Pivot);
  surface(0); advance((inArc ? arcMinMs : quarterMinMs)+10);
  surface(0x18); advance(settleMs+10);
  assert(state==Follow);
}
void assertForward() {
  // motor_check.ino, command f. Check the raw pins independently of the
  // firmware's sign settings so a second polarity inversion fails this test.
  assert(digital[4] && digital[7] && !digital[8] && digital[9] && !digital[10]);
  assert(pwm[5]>=minFollowPWM && pwm[6]>=minFollowPWM);
}
void testLaunch() {
  assert(minContrast==55 && !routeValid);
  // A single channel below the limit must block calibration. Exactly 55 passes.
  for (int span=54; span<=56; ++span) {
    for (int i=0;i<8;++i) { cal.black[i]=900; cal.white[i]=100; }
    cal.white[6]=900-span;
    assert(goodContrast()==(span>=55));
  }
  setup();
  const uint8_t invalid[]={0x00,0xff,0xe7,0x03,0xc0,0x81,0x24};
  for (uint8_t mask : invalid) {
    surface(mask); tap(); advance(deadEndMs+50);
    assert(state==Fault && !digital[4] && !pwm[5] && !pwm[6]);
    assert(!dryInterrupted && !routeValid && !pendingStartAt);
  }
  surface(0x18); tap(); advance(10);
  assertForward(); assert(pwm[5]==pwm[6]);
  assert(launchPWM==120 && pwm[5]>=launchPWM && pwm[5]<learnPWM);
  surface(0x80); advance(tickMs); assertForward(); assert(pwm[5]>pwm[6]);
  surface(0x01); advance(tickMs); assertForward(); assert(pwm[5]<pwm[6]);
  surface(0); advance(deadEndMs+36);
  assert(state==Fault && !digital[4] && route.length==0);
  tap(5050); surface(255); tap(); surface(0); tap();
  assert(state==Idle && !dryInterrupted);
  for (int c=-510;c<=510;++c) {
    steer(launchPWM,c); assertForward();
    steer(learnPWM,c); assertForward();
    steer(replayStraightPWM,c); assertForward();
  }
  startTurn(Right,false,false,clockMs,false);
  assert(digital[7] && !digital[8] && !digital[9] && digital[10]);
  startTurn(Left,false,false,clockMs,false);
  assert(!digital[7] && digital[8] && digital[9] && !digital[10]);
  startTurn(Back,false,false,clockMs,false);
  assert(digital[7] && !digital[8] && !digital[9] && digital[10]);
  startTurn(Back,false,true,clockMs,false);
  assert(!digital[7] && digital[8] && digital[9] && !digital[10]);
  halt();
  setup();
}
void testDoubleTapFromStart() {
  // After a checkpoint explore the LED says the next single tap is another checkpoint run.
  assert(dryInterrupted && statusLight(clockMs)==(clockMs%250<125));
  surface(0x18);
  tap(); tap();                                       // second tap inside doubleTapMs
  assert(state==Follow && !replay && mapActive && !dryInterrupted);
  finishOnSquare();
  assert(state==Finished && routeValid && digital[red]);
  assert(statusLight(clockMs));                       // steady: next tap replays
}
void testParkingAndRecalibration() {
  tap(5050);                                          // new maze: clears the route
  surface(255); tap(); surface(0); tap();
  assert(state==Idle && !routeValid && !dryInterrupted);
  assert(statusLight(clockMs)==(clockMs%1000<500));   // slow blink: next tap = dry run
  surface(0x18); tap();
  assert(state==Follow && !replay);
  clearBlanking(); surface(0xff); advance(finishMs+30);
  assert(state==Parking && !digital[red]);
  surface(0x07); advance(settleMs+5);
  assert(state==Pivot && !digital[red] && !routeValid);
  surface(0); advance(quarterMinMs+20); surface(0x18); advance(100);
  assert(state==Follow);
  finishOnSquare();
  assert(state==Finished && digital[red] && routeValid);
  // A plain recalibration keeps the learned route, and the hold is visible on the LED.
  digital[button]=LOW; advance(recalHoldMs+50);
  assert(statusLight(clockMs));
  digital[button]=HIGH; advance(30);
  assert(state==WhiteSample && routeValid && EEPROM.read(calAddress)==0);
  surface(255); tap(); surface(0); tap();
  assert(state==Idle && routeValid);
  setup(); assert(routeValid);
  // A button stop during provisional parking cannot signal the finish.
  surface(0x18); tap(); assert(replay);
  clearBlanking(); surface(0xff); advance(finishMs+30); assert(state==Parking);
  digital[button]=LOW; advance(movingButtonMs+6);
  assert(state==Fault && !digital[red] && !digital[standby]);
  digital[button]=HIGH; advance(30);
}
void testControlDetails() {
  // Saturation keeps the full steering difference instead of clipping one wheel.
  steer(245,40); assert(pwm[5]==255 && pwm[6]==175);
  halt();
  tap(5050); surface(255); tap(); surface(0); tap();
  surface(0x18); tap(); clearBlanking();
  assert(state==Follow && !replay);
  // A gap shorter than deadEndCm (a tape joint) is not a dead end.
  advance(startGuardMs); surface(0); advance(deadEndMs-15); surface(0x18); advance(20);
  assert(state==Follow && route.length==0);
  // One noisy off-centre tick does not reset the speed ramp.
  advance(straightRampMs+20); assert(pwm[5]==learnStraightPWM);
  surface(0x30); advance(tickMs); surface(0x18); advance(tickMs);
  assert(straightSince!=0);
  // Line lost off the right: arc toward it, then pivot right, then give up.
  surface(0x40); advance(tickMs); surface(0); advance(lineRecoveryMs+20);
  assert(state==Follow && digital[7]==1 && digital[10]==1 && pwm[5]==pivotPWM);
  surface(0x18); advance(20);
  assert(state==Follow);                              // reacquired during the search
  surface(0x40); advance(tickMs); surface(0); advance(lineRecoveryMs+lineSearchMs+400);
  assert(state==Fault);
  digital[button]=HIGH;
}
void testStraightReplay() {
  tap(5050);
  assert(state==WhiteSample);
  surface(0xff); tap();
  surface(0); tap();
  assert(state==Idle);
  // This array reads low on white. The middle intensity must retain its old state.
  surface(0); sense();
  int &channel=adc[inputPins[reverseArray ? 4 : 3]];
  channel=435; assert(sense().mask==0x08);
  channel=480; assert(sense().mask==0x08);
  channel=560; assert(sense().mask==0);
  channel=480; assert(sense().mask==0);
  surface(0x18); tap(); advance(straightRampMs+100);
  assert(!replay && mapActive && pwm[5]==learnStraightPWM && pwm[6]==learnStraightPWM);
  surface(0x30); advance(tickMs*(straightMissTicks+1));   // sustained offset ends the ramp
  assert(pwm[5]>pwm[6] && pwm[5]+pwm[6]<=2*learnPWM);
  surface(0x40); advance(tickMs);
  surface(0); advance(lineRecoveryMs-15);
  assert(state==Follow && pwm[5]>pwm[6] && route.length==0);
  surface(0x18); advance(650);
  passJunction(0xff,0x18); // a brief cross, not the finish
  assert(state==Follow && mapActive && route.length==1 && route.at(0)==Straight);
  surface(0x18); advance(900);
  finishOnSquare();
  assert(state==Finished && routeValid && route.length==1 && route.at(0)==Straight);
  setup();
  surface(0x18); tap(); advance(straightRampMs+100);
  assert(replay && pwm[5]==replayStraightPWM && pwm[6]==replayStraightPWM);
  surface(0xff); advance(25);
  assert(state==Probe && stepIndex==0);
  surface(0x18); advance(settleMs+tickMs*2);
  assert(state==Follow && stepIndex==1); // skipped the remainder of the pivot-alignment period
  advance(100);
  finishOnSquare();
  assert(state==Finished && digital[red] && !digital[standby]);
}
void approach(int cm,uint8_t sides,bool straight) {
  // This ideal plant reports tape features as the wheels pass them. Travel
  // is integrated from the two motor outputs, independent of the map state.
  uint32_t start=forwardPwmMs;
  uint32_t lead=uint32_t(probeMs)*probePWM;
  uint32_t corridor=uint32_t(cm)*dutyMsPerCm-lead;
  surface(0x18);
  for (unsigned ms=0;forwardPwmMs-start<corridor;++ms) {
    assert(state==Follow && ms<15000);
    advance(1);
  }
  surface(sides);
  advance(25);
  assert(state==Probe);
  surface(straight ? 0x18 : 0);
  for (unsigned ms=0;state==Probe;++ms) { assert(ms<probeMs+20); advance(1); }
}
void testLearnedLoop() {
  tap(5050);
  surface(255); tap(); surface(0); tap();
  surface(0x18); tap();
  approach(40,0x1f,true);                          // fork, explore straight
  assert(state==Follow && mapActive);
  approach(50,0x1f,false); takeTurn();               // two corners around a rectangle
  approach(60,0x1f,false); takeTurn();
  approach(50,0xff,false); takeTurn();               // first visit to the exit junction
  approach(60,0xff,false);                          // loop closes back at the fork
  assert(mapActive && state==Pivot && turning==Back && skipPivotExit);
  surface(0); advance(backMinMs+10);
  surface(0x18); advance(settleMs+20);               // intermediate quarter-turn line
  assert(state==Pivot && passedSideLine);
  surface(0); advance(50);
  surface(0x18); advance(settleMs+20); assert(state==Follow);
  approach(60,0xf8,true); assert(state==Follow);     // now enter the unexplored goal spur
  surface(0x18); advance(1300);
  finishOnSquare();
  assert(state==Finished && routeValid && digital[red] && !digital[standby]);
  assert(route.length==2 && route.at(0)==Left && route.at(1)==Straight);
  setup(); surface(0x18); tap();
  assert(replay);
  approach(40,0x1f,true); assert(turning==Left); takeTurn();
  approach(60,0xf8,true); assert(state==Follow && stepIndex==2);
  surface(0x18); advance(1300);
  finishOnSquare();
  assert(state==Finished && digital[red] && !digital[standby]);
  // A sustained box before the planned turn must fault in both replay profiles.
  surface(0x18); tap(); clearBlanking();
  assert(replay && arcsOn==useArcTurns);
  surface(0xff); advance(finishTravelMs+30);
  assert(state==Fault && digital[red] && !digital[standby] && routeValid);
  digital[safeJumperPin]=LOW;
  surface(0x18); tap(); clearBlanking();
  assert(replay && !arcsOn && runReplayStraightPWM==safeReplayStraightPWM);
  surface(0xff); advance(finishTravelMs+30);
  assert(state==Fault && digital[red] && !digital[standby] && routeValid);
  digital[safeJumperPin]=HIGH;
  tap(5050);
  surface(255); tap(); surface(0); tap();
  surface(0x18); tap(); advance(250);
  surface(0xff); advance(finishMs+30);
  surface(0x18); advance(settleMs+15);
  assert(state==Pivot && !digital[red] && digital[standby] && !routeValid);
  digital[button]=LOW; advance(35); digital[button]=HIGH; advance(35);
}
void testStorageCompatibility() {
  Route packed;
  for (uint8_t i=0;i<Route::capacity;++i) packed.set(i,Turn(i%4));
  for (uint8_t i=0;i<Route::capacity;++i) assert(packed.at(i)==Turn(i%4));
  assert(packed.packed[0]==0xe4 && packed.packed[47]==0xe4);
  packed.set(190,Left);
  assert(packed.at(189)==Right && packed.at(190)==Left && packed.at(191)==Left);

  uint8_t legacy[1+Route::capacity]={};
  legacy[0]=5;
  legacy[1]=Left; legacy[2]=Straight; legacy[3]=Back; legacy[4]=Right; legacy[5]=Left;
  assert(record(pathAddress,legacy,sizeof(legacy),legacyRouteTag,true));
  setup();
  assert(routeValid && route.length==5 && route.at(0)==Left && route.at(4)==Left);
  assert(route.at(1)==Straight && route.at(2)==Back && route.at(3)==Right);
  // Boot must leave a legacy route and its unused bytes intact.
  assert(EEPROM.read(pathAddress)==legacyRouteTag);
  EEPROM.mem[pathAddress+1+Route::capacity]^=1;
  setup(); assert(!routeValid);
  legacy[3]=4;
  assert(record(pathAddress,legacy,sizeof(legacy),legacyRouteTag,true));
  setup(); assert(!routeValid);
  // A long fallback path cannot use a stale 48-entry braking profile.
  packed.length=Route::capacity;
  assert(record(pathAddress,&packed,sizeof(packed),routeTag,true));
  assert(record(legAddress,legCm,sizeof(legCm),legTag,true));
  setup(); assert(routeValid && !legCmValid);
}
int main() {
  for(int a=0;a<4;++a) for(int b=0;b<4;++b) {
    Route path; path.append(Turn(a)); path.append(Back); path.append(Turn(b));
    assert(path.length==1 && path.at(0)==(a+2+b)%4);
  }
  Route full;
  for(int i=0;i<Route::capacity;++i) assert(full.append(Straight));
  assert(!full.append(Left));
  setup(); assert(state==WhiteSample && !digital[standby]);
  surface(255); tap(); tap(); assert(state==WhiteSample);
  tap(); surface(0); tap(); assert(state==Idle);
  testLaunch();
  surface(0x18); tap(); assert(state==Follow && !replay);
  surface(0x30); advance(15);
  assert(pwm[5]==launchPWM && pwm[6]==launchPWM);
  advance(launchStraightMs); assert(pwm[5]>pwm[6]);
  passJunction(0x1f,0); takeTurn();
  assert(route.length==1 && route.at(0)==Left);
  finishOnSquare();
  assert(state==Finished && digital[red] && !digital[standby] && routeValid);
  setup(); assert(state==Idle && routeValid);
  surface(0x18); tap(); assert(replay);
  passJunction(0xf8,0x18); assert(state==Fault && !digital[standby]);
  surface(0x18); tap(); assert(replay && stepIndex==0);
  passJunction(0x1f,0); takeTurn();
  finishOnSquare(); assert(state==Finished && digital[red]);
  EEPROM.mem[pathAddress+2]^=1;
  setup(); assert(!routeValid);
  surface(0x18); tap(); advance(startGuardMs+20); surface(0); advance(deadEndMs+15);
  assert(state==Pivot && turning==Back);
  advance(turnTimeoutMs+10); assert(state==Fault && !digital[standby]);
  assert(dryInterrupted);
  surface(0x18); tap(); assert(state==Fault);         // waiting for a possible second tap
  advance(doubleTapMs+5);
  assert(state==Follow && !replay && mapActive);      // checkpoint explore still maps
  finishOnSquare();
  assert(state==Finished && !routeValid); // A checkpoint suffix must never replace a full route.
  testDoubleTapFromStart();
  testStraightReplay();
  testLearnedLoop();
  testParkingAndRecalibration();
  testControlDetails();
  testStorageCompatibility();
  puts("PASS: contrast, blocked starts, motor_check polarity, forward-only PD, calibration, steering, speed ramp, junctions, U-turn, loop shortcut, replay, finish, timeout, EEPROM, restarts, parking drift, LEDs, SAFE jumper, gaps and line search");
}
