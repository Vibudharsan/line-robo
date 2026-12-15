#include <Arduino.h>
#include <EEPROM.h>
#include <string.h>
#include "Settings.h"
#include "Route.h"
#include "CourseMap.h"

#if defined(__AVR__)
extern "C" char __heap_start;   // linker symbols for the stack-headroom report
extern "C" char *__brkval;
#endif

namespace {
constexpr uint8_t inputPins[] = {A0,A1,A2,A3,A4,A5,A6,A7};
constexpr uint8_t button = 2, standby = 4, red = 12, status = LED_BUILTIN;
struct Motor { uint8_t pwm, in1, in2; };
constexpr Motor motorA{5,7,8}, motorB{6,9,10};
constexpr uint8_t flipA=1, flipB=2, swapAB=4;
constexpr uint8_t defaultWiring=(leftSign<0 ? flipA : 0) | (rightSign<0 ? flipB : 0);
uint8_t wiring=defaultWiring;
struct Calibration { int16_t white[8], black[8]; };
Calibration cal;
int16_t adcGain[8];
Route route;
uint8_t legCm[CourseMap::capacity];
CourseMap course;
enum State { Idle, LineSample, FloorSample, Follow, Probe, Pivot, Parking, AlignJunction, BackOff, Finished, Fault };
State state;
bool checkpointRun;  // A partial course must never replace a START-to-END route.
bool replay, routeValid, legCmValid, pressed, rawButton, sawLeft, sawRight;
uint8_t leftVotes, rightVotes;
constexpr uint8_t sideFrames = 4;
bool mapActive, completeMap, traceValid, powered, haveError, statusLit, replaySelected;
bool modeRaw, modeHeld;
uint32_t modeChanged, lastCenterAt, narrowAt, probeClearAt;
uint16_t alignMs, recentProbeMs;
bool checkpointArmed, arcsOn, exploreMode, goalSaved, fastRun;
uint32_t pendingStartAt, faultAt;
int runReplayPWM = replayPWM, runReplayStraightPWM = replayStraightPWM;
bool skipPivotExit, passedSideLine, passingStraight, inArc, pivotRightSpin;
uint8_t gapTicks;
constexpr uint8_t gapMinTicks = replacement ? 10 : 20;  // 20/40 ms away from centre
uint8_t stepIndex;
uint32_t changed, downAt, stateAt, lastTick, broadAt, centeredAt, blankAt;
uint32_t startedAt, straightSince;
// Signed PWM*ms since the axle left the last junction; may start negative or
// positive where the axle is known to be behind or past the junction centre.
int32_t legDutyMs, probeStartDuty, boxLegDuty, backTarget;
uint32_t boxTravelDuty;
uint8_t lastMask, activeMask, forwardDuty, centerHistory, straightMiss;
uint8_t startLineCount;
bool throughJunction;
int previousDerivative;
int16_t smoothedError;  // Q5, for the slower steering response under load
bool preferLeftBack, backSawTape;
bool brakingPivot, brakingBeforeTurn, deadEndTurn, relaunching;
bool guideThrough, slowReturn, junctionPaused, exitPending;
int8_t probeSpin;
uint32_t probeSpinAt;
int8_t driftSide;
bool edgeLost, edgeReturned;
bool liveTelemetry = false;
uint32_t stillSince;
int stillErr;
uint8_t stillMask;
int16_t cmdLeft, cmdRight;
int previousError, lastA, lastB;
uint32_t softRevUntil, lastTelemAt;
Turn turning;
// Standard Test 4 stores records through byte 621 (380 + 2 + 48*5).
// Use free Nano EEPROM for ALT. The physical motor wiring is shared.
constexpr int calAddress = 624, pathAddress = calAddress + sizeof(Calibration) + 3;
// Reserve the old interrupted-trial byte so existing braking data stays at 712.
// Never infer a checkpoint start from that byte. It can outlive any number of resets.
constexpr int oldDryFlagAddress = pathAddress + sizeof(Route) + 3, legAddress = oldDryFlagAddress + 1;
// White-line ALT must learn this surface and course before enabling MAIN.
// The old black-line build used C1/D2/A2 (A1 for 300 RPM) at these addresses.
constexpr uint8_t calTag = 0xC2, routeTag = 0xD3, legTag = replacement ? 0xA3 : 0xA4;
constexpr int wiringAddress=360;
constexpr uint8_t wiringTag=0xB4;
static_assert(calAddress >= 622 && wiringAddress+4 <= calAddress, "ALT overlaps Test 4");

// Two separate EEPROM records. Commit byte written last so a partial write
// fails validation. A zero-length route is valid for a straight course.
uint16_t crcByte(uint16_t crc, uint8_t value) {
  crc ^= uint16_t(value) << 8;
  for (uint8_t i=0; i<8; ++i)
    crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  return crc;
}
bool record(int address, void *data, unsigned count, uint8_t tag, bool save) {
  uint8_t *bytes = static_cast<uint8_t*>(data);
  if (save) EEPROM.update(address, 0);
  else if (EEPROM.read(address) != tag) return false;
  uint16_t crc = 0xffff;
  for (unsigned i=0; i<count; ++i) {
    if (save) EEPROM.update(address+1+i, bytes[i]);
    else bytes[i] = EEPROM.read(address+1+i);
    crc = crcByte(crc, bytes[i]);
  }
  int trailer = address+1+count;
  if (!save) return EEPROM.read(trailer)==uint8_t(crc) &&
                    EEPROM.read(trailer+1)==uint8_t(crc>>8);
  EEPROM.update(trailer, uint8_t(crc));
  EEPROM.update(trailer+1, uint8_t(crc>>8));
  EEPROM.update(address, tag);
  return true;
}
bool loadRoute() {
  return record(pathAddress,&route,sizeof(route),routeTag,false) && route.length<=Route::capacity;
}
// True only while steer() drives MAIN line following: full battery there,
// every other command (kicks, turns, probing, dry run) at 6 V strength.
bool fullSupply, lastFullSupply;
void wheel(const Motor &m, int speed, bool brake) {
  // Never hold a wheel in its stall zone: there it whines without turning.
  if (motorRunPWM && speed && abs(speed)<motorRunPWM)
    speed=abs(speed)*4>=motorRunPWM*3 ? (speed>0 ? motorRunPWM : -motorRunPWM) : 0;
  if (supplyScale!=256 && !fullSupply) speed=int(int32_t(speed)*supplyScale>>8);
  if (speed == 0 && brake) {
    digitalWrite(m.in1, HIGH);
    digitalWrite(m.in2, HIGH);
    analogWrite(m.pwm, 255);
    return;
  }
  digitalWrite(m.in1, speed>0);
  digitalWrite(m.in2, speed<0);
  analogWrite(m.pwm, abs(speed));
}
void drive(int left, int right, uint8_t map=wiring, bool brake=useShortBrake) {
  left = constrain(left,-maxPWM,maxPWM);
  right = constrain(right,-maxPWM,maxPWM);
  cmdLeft=left;
  cmdRight=right;
  // Keep steering and odometry in chassis coordinates. Apply the physical
  // channel assignment and polarity exactly once, at the output pins.
  int a=(map & swapAB) ? right : left;
  int b=(map & swapAB) ? left : right;
  if (map & flipA) a=-a;
  if (map & flipB) b=-b;
  const uint32_t now=millis();
  if ((lastA>0 && a<0) || (lastA<0 && a>0) || (lastB>0 && b<0) || (lastB<0 && b>0))
    softRevUntil=now+18;
  int outA=a, outB=b;
  // Soften sudden forward-to-reverse current spikes to protect Nano VIN without bulk caps.
  if (softRevUntil && int32_t(now-softRevUntil)<0) {
    outA=constrain(a,-minFollowPWM,minFollowPWM);
    outB=constrain(b,-minFollowPWM,minFollowPWM);
  } else {
    softRevUntil=0;
  }
  const bool redo=!powered || fullSupply!=lastFullSupply;
  lastFullSupply=fullSupply;
  if (redo || outA != lastA) wheel(motorA,outA,brake);
  if (redo || outB != lastB) wheel(motorB,outB,brake);
  if (!powered) digitalWrite(standby,HIGH);
  lastA=outA;
  lastB=outB;
  // The reversal ramp can limit both wheels for 18 ms after a turn.
  int average=(left+right)/2;
  if (softRevUntil) average=(constrain(left,-minFollowPWM,minFollowPWM)+
                             constrain(right,-minFollowPWM,minFollowPWM))/2;
  forwardDuty=average>0 ? average : 0;
  powered=true;
}
bool loadedTrial() { return replacement && !replay; }
// PD spikes must never turn line following into a pivot. Only deliberate
// manoeuvres (turns, recovery and practice back-off) may request reverse.
void steer(int base, int correction) {
  const int ceiling = replacement && !replay ? startPWM : maxPWM;
  if (replacement) {
    // Test 7: keep the inside wheel turning. Lift both wheels if needed,
    // so the wheel difference stays exactly 2 x correction.
    const int lim=replay ? replaySteerLimitPWM : steerLimitPWM;
    correction=constrain(correction,-lim,lim);
    base=max(base,motorRunPWM+abs(correction));
    base=min(base,ceiling-abs(correction));
    fullSupply=replay && state==Follow;
    drive(base+correction,base-correction);
    fullSupply=false;
    return;
  }
  const int limit=min(base-minFollowPWM,(ceiling-minFollowPWM)/2);
  correction=constrain(correction,-limit,limit);
  // Final Test 2. Keep the mean duty fixed through steering corrections.
  // Raising both wheels here was driving the robot off the tape at 135/235.
  base=min(base,ceiling-abs(correction));
  fullSupply=replay && state==Follow;
  drive(base+correction,base-correction);
  fullSupply=false;
}
uint16_t legCmNow() { return legDutyMs<=0 ? 0 : uint16_t((legDutyMs + dutyMsPerCm/2)/dutyMsPerCm); }
void halt() {
  digitalWrite(standby,LOW);
  analogWrite(motorA.pwm,0);
  analogWrite(motorB.pwm,0);
  softRevUntil=0;
  cmdLeft=cmdRight=0;
  lastA=lastB=0;
  powered=false;
  forwardDuty=0;
}
bool moving() { return state==Follow || state==Probe || state==Pivot || state==Parking || state==AlignJunction || state==BackOff; }
// Keep the last fault available after battery removal, even if USB resets the board.
constexpr int faultAddress=legAddress+sizeof(legCm)+3, runMarkerAddress=faultAddress+1;
constexpr int logAddress=runMarkerAddress+1;
constexpr uint8_t logTag=0xE1, logCapacity=48;
struct __attribute__((packed)) LogEntry { uint8_t kind, a, b; uint16_t val; };
static_assert(logAddress+2+logCapacity*sizeof(LogEntry)<=1024, "ALT exceeds Nano EEPROM");
LogEntry runLog[logCapacity];
uint8_t logHead=0, logCount=0;
bool loggedSearch=false;
void logEvent(uint8_t kind, uint8_t a, uint8_t b, uint16_t val) {
  runLog[logHead] = {kind, a, b, val};
  logHead = (logHead + 1) % logCapacity;
  if (logCount < logCapacity) ++logCount;
}
void saveRunLog() {
  EEPROM.update(logAddress, 0);
  EEPROM.update(logAddress + 1, logCount);
  uint8_t start = logCount < logCapacity ? 0 : logHead;
  for (uint8_t i = 0; i < logCount; ++i) {
    const LogEntry &e = runLog[(start + i) % logCapacity];
    int addr = logAddress + 2 + int(i) * sizeof(LogEntry);
    const uint8_t *p = reinterpret_cast<const uint8_t*>(&e);
    for (unsigned k = 0; k < sizeof(LogEntry); ++k) EEPROM.update(addr + k, p[k]);
  }
  EEPROM.update(logAddress, replacement ? 0xE2 : logTag);
}
void printJunction(uint16_t cm, uint8_t exits, uint8_t move) {
  Serial.print(F("J cm=")); Serial.print(cm);
  Serial.print(F(" exits=")); Serial.print(exits);
  Serial.print(F(" move=")); Serial.println(move);
}
void dumpRunLog() {
  const bool newDriveLog=EEPROM.read(logAddress)==0xE2;
  if (!newDriveLog && EEPROM.read(logAddress) != logTag) {
    Serial.println(F("No saved run log"));
    return;
  }
  uint8_t count = EEPROM.read(logAddress + 1);
  if (count > logCapacity) count = logCapacity;
  Serial.print(F("Saved run log (")); Serial.print(count); Serial.println(newDriveLog ? F(" events): [ALT-1000]") : F(" events):"));
  for (uint8_t i = 0; i < count; ++i) {
    LogEntry e;
    int addr = logAddress + 2 + int(i) * sizeof(LogEntry);
    uint8_t *p = reinterpret_cast<uint8_t*>(&e);
    for (unsigned k = 0; k < sizeof(LogEntry); ++k) p[k] = EEPROM.read(addr + k);
    if (e.kind == 'J') {
      printJunction(e.a,e.b,e.val);
    } else if (e.kind == 'G') {
      Serial.print(F("G cm=")); Serial.println(e.val);
    } else if (e.kind == 'P') {
      Serial.print(F("P turn=")); Serial.print(e.a);
      Serial.print(F(" ms=")); Serial.println(e.val);
    } else if (e.kind == 'L') {
      Serial.print(F("LineSearch dir=")); Serial.print(e.a ? '+' : '-');
      Serial.print(F(" err=")); Serial.print(e.b);
      Serial.print(F(" cm=")); Serial.println(e.val);
    } else if (e.kind == 'R') {
      Serial.print(F("Resync cm=")); Serial.print(e.a);
      Serial.print(F(" exits=")); Serial.println(e.b);
    } else if (e.kind == 'F') {
      Serial.print(F("Stop code=")); Serial.print(e.a);
      Serial.print(F(" cm=")); Serial.println(e.val);
    }
  }
}
constexpr uint8_t runInProgress=0xB7;
enum StopCode : uint8_t {
  ButtonStop=1, UnexpectedNode=2, MissingExit=3, MapLost=4, StorageFull=5, BadStart=6,
  BackTimeout=8, TurnTimeout=9, EarlyGoal=10, LostStart=11, LostSide=12, BarBlocked=13, Stuck=14, NoSavedRoute=20,
  SaveFailed=21
};
const __FlashStringHelper *stopMessage(uint8_t code) {
  switch (code) {
    case ButtonStop: return F("Stopped by button");
    case UnexpectedNode: return F("Unexpected junction");
    case MissingExit: return F("Stored exit missing");
    case MapLost: return F("Map lost after finish");
    case StorageFull: return F("No route storage");
    case BadStart: return F("Start blocked: no centre sensor on line");
    case BackTimeout: return F("Back-off timeout");
    case TurnTimeout: return F("Turn timeout");
    case EarlyGoal: return F("Finish before end of route");
    case LostStart: return F("Start line lost");
    case LostSide: return F("Line lost off side");
    case BarBlocked: return F("Junction still covered");
    case Stuck: return F("Stuck: driven but not moving");
    case NoSavedRoute: return F("No valid saved route");
    case SaveFailed: return F("Route save failed. TRIAL only");
    default: return F("none");
  }
}
void fail(StopCode code) {
  halt();
  checkpointArmed=false;
  const bool correcting=state==Probe && probeSpin;
  logEvent('F', code, state, legCmNow());
  state=Fault;
  // Report immediately, while the EEPROM still has the interrupted marker.
  Serial.print(stopMessage(code));
  if (replacement && code==LostSide) Serial.print(correcting ? F(" probe") : F(" follow"));
  if (replacement && code==TurnTimeout) {
    Serial.print(F(" move=")); Serial.print(uint8_t(turning));
  }
  if (replacement && (code==LostSide || code==TurnTimeout)) {
    Serial.print(F(" ms="));
    Serial.print(lastTick-(code==TurnTimeout ? stateAt : correcting ? probeSpinAt : blankAt));
  }
  if (code==BarBlocked || (replacement && (code==LostSide || code==TurnTimeout))) {
    Serial.print(F(" mask=")); Serial.print(activeMask);
  }
  if (replacement && code==TurnTimeout && deadEndTurn) {
    Serial.print(F(" spin=")); Serial.print(pivotRightSpin ? 'R' : 'L');
    Serial.print(F(" seen=")); Serial.print(backSawTape);
  }
  Serial.println();
  saveRunLog();
  EEPROM.update(faultAddress,code);
  EEPROM.update(runMarkerAddress,0);
  faultAt=millis();
}
// Send the saved route only while stationary. The checksum covers the
// decision count, every (turn, length) pair and the final box leg.
void reportPlan() {
  if (!routeValid || !legCmValid || route.length>=CourseMap::capacity || !replaySelected) return;
  uint16_t crc=crcByte(0xffff,route.length);
  Serial.print(F("Plan "));
  for (uint8_t i=0; i<route.length; ++i) {
    const uint8_t turn=route.at(i);
    crc=crcByte(crcByte(crc,turn),legCm[i]);
    Serial.print(char('A'+turn));
    Serial.print(legCm[i]);
  }
  Serial.print('G');
  Serial.print(legCm[route.length]);
  Serial.print('#');
  Serial.println(crcByte(crc,legCm[route.length]));
}
void reportStatus() {
  Serial.println(replacement ? F("ALT white line [ALT-1000]") : F("ALT white line / black floor"));
  Serial.println(replaySelected ? F("MAIN: saved route") :
                 checkpointArmed ? F("TRIAL: checkpoint, no save") : F("TRIAL: learn from START"));
  if (EEPROM.read(runMarkerAddress)==runInProgress)
    Serial.println(F("Previous run ended without a recorded stop. Check power."));
  Serial.print(F("Last recorded fault: "));
  Serial.println(stopMessage(EEPROM.read(faultAddress)));
}
void capture(int16_t *target) {
  for (uint8_t i=0;i<8;++i) {
    if (fastAdcPrescaler) (void)analogRead(inputPins[i]);
    long sum=0;
    for (uint8_t j=0;j<32;++j) sum+=analogRead(inputPins[i]);
    target[i]=sum/32;
  }
}
bool goodContrast() {
  for (uint8_t i=0;i<8;++i) {
    // Normalize the white line to 255 and the black floor to 0, irrespective of the sensor voltage direction.
    int span=cal.white[i]-cal.black[i];
    if (abs(span)<minContrast) {
      Serial.print(F("Calibration rejected A")); Serial.print(i);
      Serial.print(F(" contrast ")); Serial.print(abs(span));
      Serial.print(F(" minimum ")); Serial.println(minContrast);
      return false;
    }
    // Division is paid once on calibration/load, instead of eight times a frame.
    int16_t gain=(255L*4096 + abs(span)/2)/abs(span);
    adcGain[i]=span<0 ? -gain : gain;
  }
  return true;
}
void follow(uint32_t now, bool keepStraight = false) {
  state=Follow;
  brakingPivot=relaunching=exitPending=junctionPaused=false;
  loggedSearch=edgeLost=edgeReturned=false;
  driftSide=0;
  stateAt=now;
  blankAt=0;
  lastMask=0;
  lastCenterAt=now;
  if (!keepStraight) straightSince=0;
  straightMiss=0;
  previousError=0;
  haveError=false;
  inArc=false;
  passingStraight=false;
}
void startRun(uint32_t now) {
  preferLeftBack=false;
  pendingStartAt=0;
  checkpointRun=checkpointArmed && !replaySelected;
  checkpointArmed=false;
  // Jumpers are read at every start so they can be changed between runs.
  bool safe=digitalRead(safeJumperPin)==LOW;
  arcsOn=useArcTurns && !safe;
  runReplayPWM=safe ? safeReplayPWM : replayPWM;
  runReplayStraightPWM=safe ? safeReplayStraightPWM : replayStraightPWM;
  exploreMode=practiceExploreAfterFinish;
  goalSaved=false;
  replay=replaySelected;
  // Trial mapping reuses route RAM. Reload the saved route before each replay.
  if (replay && (!routeValid || !loadRoute())) {
    replaySelected=routeValid=legCmValid=false;
    fail(NoSavedRoute);
    return;
  }
  if (replay && replacement) {
    // Reload both records on every start. A missing or stale leg record
    // still allows the saved turn sequence, at approach speed only.
    legCmValid=route.length<CourseMap::capacity &&
               record(legAddress,legCm,sizeof(legCm),legTag,false);
  }
  // Unmapped fallback traces and checkpoint practice retain baseline speeds.
  fastRun=useSpeedProfile && !safe && !checkpointRun && (!replay || legCmValid);
  if (fastRun && replay) runReplayStraightPWM=replayCruisePWM;
  if (!replay) {
    route.length=0;
    course.reset();
    // Map even after a checkpoint restart: the frontier search cannot circle a
    // loop the way wall-following can. Only a continuous run from START is saved.
    mapActive=completeMap=true;
    traceValid=true;
  }
  Serial.print(replay ? F("Run: replay") : checkpointRun ? F("Run: checkpoint explore, not saved")
                                                            : F("Run: dry from START"));
  if (replacement) Serial.print(F(" [ALT-1000]"));
  Serial.println();
  if (safe) Serial.println(F("SAFE: slow replay"));
  if (exploreMode && !replay) Serial.println(F("Practice exploration enabled"));
  stepIndex=0;
  recentProbeMs=probeMs;
  activeMask=0;
  legDutyMs=0;
  EEPROM.update(runMarkerAddress,runInProgress);
  logHead=logCount=0;
  loggedSearch=false;
  startedAt=now;
  digitalWrite(red,LOW);
  follow(now);
  // Give both wheels the same first command after the start checks.
  // Test 12: the dry run launches at 170 (245 on 8 V shot it off the line).
  const int launch=replay ? forwardStartPWM : trialExitPWM;
  drive(launch,launch);
}
void releaseButton(uint32_t now, uint32_t duration) {
  startLineCount=0;
  activeMask=0;
  if (duration>=recalHoldMs) {
    halt();
    pendingStartAt=0;
    checkpointArmed=false;
    digitalWrite(red,LOW);
    state=LineSample;
    if (duration>=wipeHoldMs) {
      // Clear on release even if power is removed before the next samples.
      EEPROM.update(pathAddress,0);
      EEPROM.update(legAddress,0);
      EEPROM.update(oldDryFlagAddress,0);
      EEPROM.update(calAddress,0);
      EEPROM.update(faultAddress,0);
      EEPROM.update(runMarkerAddress,0);
      replaySelected=routeValid=legCmValid=false;
      Serial.println(F("Cleared. Tap white then black"));
    } else {
      EEPROM.update(calAddress,0);
      Serial.println(F("Kept. Tap white then black"));
    }
  } else if (duration>=1000) {
    // An early release during a long hold must not launch the robot.
    pendingStartAt=0;
    Serial.println(F("3s recal, 5s erase"));
  } else if (state==LineSample) {
    capture(cal.white);
    state=FloorSample;
  } else if (state==FloorSample) {
    capture(cal.black);
    if (!goodContrast()) { state=LineSample; return; }
    record(calAddress,&cal,sizeof(cal),calTag,true);
    Serial.println(F("Calibration saved"));
    state=Idle;
  } else if (state==Idle || state==Finished || state==Fault) {
    if (!pendingStartAt) pendingStartAt=now;
  }
}
bool ignoreRelease;
void handleButton(uint32_t now) {
  bool down=digitalRead(button)==LOW;
  if (down!=rawButton) { rawButton=down; changed=now; }
  const uint8_t stableMs = down && moving() ? movingButtonMs : 25;
  if (now-changed<stableMs || pressed==down) return;
  pressed=down;
  if (down) {
    downAt=now;
    ignoreRelease=moving();
    if (ignoreRelease) fail(ButtonStop);
  } else if (!ignoreRelease) releaseButton(now,now-downAt);
}
void handleMode(uint32_t now, bool locked) {
  const bool down=digitalRead(modeButton)==LOW;
  if (down!=modeRaw) { modeRaw=down; modeChanged=now; }
  // Ignore a press begun during motion, even when held through the finish.
  if (locked) { modeHeld=down; return; }
  if (down==modeHeld || now-modeChanged<35) return;
  modeHeld=down;
  if (!down) return;
  if (!routeValid) {
    Serial.println(F("No saved route. TRIAL only"));
    return;
  }
  checkpointArmed=false;
  replaySelected=!replaySelected;
  if (state==Fault || state==Finished) state=Idle;
  digitalWrite(red,LOW);
  Serial.println(replaySelected ? F("MAIN selected") : F("TRIAL selected"));
}
void startTurn(Turn move, bool left, bool right, uint32_t now, bool arc) {
  turning=move;
  deadEndTurn=replacement && move==Back && !left && !right;
  brakingBeforeTurn=replacement && !arc;
  backSawTape=false;
  state=Pivot;
  stateAt=now;
  gapTicks=0;
  lastMask=0;
  centeredAt=0;
  probeSpinAt=0;
  inArc=arc && (move==Left || move==Right);
  // At a junction a return to the nearest frontier can require a U-turn.
  // Rotate through the empty side if possible. With two side exits, count
  // the intermediate line and leave it before accepting the return line.
  skipPivotExit=move==Back && left && right;
  passedSideLine=false;
  if (inArc) {
    drive(move==Right ? arcOuterPWM : arcInnerPWM, move==Right ? arcInnerPWM : arcOuterPWM);
  } else {
    // A dead end has only one way out. Reuse the spin direction that
    // most recently acquired a side branch under load. At a junction
    // the empty side still decides which way to turn back.
    pivotRightSpin=deadEndTurn ? !preferLeftBack : (move==Right || (move==Back && !right));
    int speed=pivotRightSpin ? pivotPWM : -pivotPWM;
    if (brakingBeforeTurn) drive(0,0);
    else drive(speed,-speed);
  }
}
void notePivot(uint16_t ms) {
  // Keep the original compact live format. Saved logs also include the turn.
  logEvent('P', uint8_t(turning), 0, ms);
  Serial.print(F("P ms=")); Serial.println(ms);
}
void choose(bool left, bool straight, bool right, uint32_t now, uint16_t recoveredMs=0) {
  Turn move;
  if (replay) {
    if (stepIndex>=route.length) { fail(UnexpectedNode); return; }
    move=route.at(stepIndex++);
    if ((recoveredMs && move==Back) || (move==Left && !left) || (move==Right && !right) || (move==Straight && !straight)) {
      fail(MissingExit); return;
    }
  } else {
    uint8_t exits = (left << Left) | (straight << Straight) | (right << Right);
    const uint16_t cm = legCmNow();
    const uint16_t mapCm = cm == 0 ? 1 : cm;
    if (mapActive) mapActive=course.arrive(exits,mapCm);
    // A confirmed recovery has already traversed its only side exit.
    if (replacement && recoveredMs) move=left ? Left : Right;
    else if (mapActive) {
      // Once the box is known, head back to it if the dry budget would run out.
      bool headHome=course.goalKnown() &&
          now-startedAt + uint32_t(course.cmToGoal())*learnCsPerCm*10UL > dryBudgetMs;
      mapActive=course.explore(move,headHome);
    }
    if (!mapActive && !goalSaved && traceValid && mapCm<=255) {
      // A bad return distance must not lock us into wall-following for the
      // rest of the run. Rebuild a local graph but retain the full START trace.
      course.reset();
      completeMap=false;
      mapActive=course.arrive(exits,mapCm) && (recoveredMs || course.explore(move));
      logEvent('R', uint8_t(mapCm), exits, mapActive ? uint16_t(move) : 0xffff);
      Serial.println(F("Map resynchronised"));
    }
    if (mapActive) course.depart(move);
    else if (goalSaved) { fail(MapLost); return; }
    else move=left ? Left : straight ? Straight : right ? Right : Back;
    if (traceValid && !goalSaved) traceValid=route.append(move);
    if (!traceValid && (!mapActive || !completeMap)) { fail(StorageFull); return; }
    logEvent('J', uint8_t(cm > 255 ? 255 : cm), exits, uint16_t(move));
    // Bench log for odometry calibration: leg length, exits seen, move taken.
    printJunction(cm,exits,uint8_t(move));
  }
  legDutyMs=0;
  if (replacement && recoveredMs) {
    turning=move;
    preferLeftBack=left;
    if (!replay) notePivot(recoveredMs);
    follow(now);
    brakingPivot=true;
    return;
  }
  if (move==Straight) {
    bool keep = replay && straightSince != 0;
    follow(now, keep);
    int sp = replay ? runReplayStraightPWM : probePWM;
    drive(sp,sp);
    return;
  }
  startTurn(move,left,right,now,false);
}
// Save the best route known now. A planned route needs the bot at the goal.
// allowTrace: fall back to the travelled turn sequence if planning fails.
bool saveRoute(bool allowTrace) {
  memset(legCm,0,sizeof(legCm));
  bool planned=completeMap && mapActive && course.atGoal() && course.plan(route,preferShortestDistance,legCm);
  if (planned || (allowTrace && traceValid)) {
    // Never pair a newly committed route with a previous route's braking data
    // if power is disconnected between the two EEPROM records.
    EEPROM.update(legAddress,0);
    // Read back through the same CRC/length checks used on a cold boot.
    routeValid=record(pathAddress,&route,sizeof(route),routeTag,true) && loadRoute();
    legCmValid=routeValid && planned && record(legAddress,legCm,sizeof(legCm),legTag,true) &&
               record(legAddress,legCm,sizeof(legCm),legTag,false);
    if (!routeValid) return false;
  } else if (!goalSaved || !loadRoute()) {
    // A route from a previous trial is not proof this trial succeeded.
    return false;
  }
  Serial.println(planned ? F("Mapped route") : allowTrace && traceValid ? F("Travelled route")
                                             : F("Route unchanged"));
  return routeValid;
}
#if defined(__AVR__)
// Stack headroom: paint free RAM at boot, report how much was never touched.
void paintStack() {
  char *p=__brkval ? __brkval : &__heap_start;
  char *sp=reinterpret_cast<char*>(SP);
  while (p<sp-16) *p++=0xA5;
}
uint16_t untouchedRam() {
  char *p=__brkval ? __brkval : &__heap_start;
  char *sp=reinterpret_cast<char*>(SP);
  uint16_t n=0;
  while (p<sp && *p==char(0xA5)) { ++p; ++n; }
  return n;
}
#endif
void finish(uint32_t now) {
  halt();
  // Only report a route mismatch after the final width check. A broad
  // crossing may have narrowed back to tape during the parking approach.
  if (replay && stepIndex!=route.length) { fail(EarlyGoal); return; }
  if (!replay) {
    // Last leg to the leading edge of the box, including the sensor lead.
    // Otherwise the PC has no way to distinguish the last turn from END.
    const uint16_t goalCm=uint16_t((boxLegDuty+int32_t(sensorLeadMm+5)*dutyMsPerCm/10)/dutyMsPerCm);
    logEvent('G',0,0,goalCm);
    Serial.print(F("G cm=")); Serial.println(goalCm);
  }
  if (!replay && !checkpointRun) {
    if (mapActive && !course.atGoal()) mapActive=course.arrive(0,uint16_t((boxLegDuty+dutyMsPerCm/2)/dutyMsPerCm),true);
    // After explore-after-finish the earlier saved route stands unless planning improves it.
    replaySelected=saveRoute(!goalSaved);
    if (!replaySelected) { fail(SaveFailed); return; }
    Serial.print(F("MAIN: saved route, decisions="));
    Serial.println(route.length);
  } else if (checkpointRun) {
    Serial.println(F("Done. D2 at START"));
  }
  EEPROM.update(runMarkerAddress,0);
  saveRunLog();
#if defined(__AVR__)
  eeprom_busy_wait();
#endif
  state=Finished;
  // Do not signal completion while EEPROM writes are still pending.
  digitalWrite(red,HIGH);
  Serial.print(replay ? F("Replay ms: ") : F("Dry attempt ms: "));
  Serial.println(now-startedAt);
  if (liveTelemetry && !checkpointRun) reportPlan();
  if (!replay && !checkpointRun && now-startedAt>dryPracticeTargetMs)
    Serial.println(F("Over practice target"));
#if defined(__AVR__)
  Serial.print(F("Untouched RAM bytes: "));
  Serial.println(untouchedRam());
#endif
}
struct Reading { uint8_t mask; int error; }; // -112 left, +112 right
int pdCorrection(int error, int delta, uint32_t elapsed) {
  const int kp = replay ? replayProportionalPWM : proportionalPWM;
  const int kd = replay ? replayDerivativePWMms : derivativePWMms;
  if (replacement) {
    // Differentiate over a filtered 40 ms window. A one-tick change in
    // the array centroid is too noisy to damp a heavy, fast wheel.
    const int target=error*32;
    if (!haveError || elapsed>=40) smoothedError=target;
    const int diff=target-smoothedError;
    smoothedError+=int(int32_t(diff)*int16_t(min(elapsed,40UL))/40);
    return int((int32_t(kp)*error + int32_t(kd)*diff/(32*40))/112);
  }
  // delta is the change over `elapsed` ms, so kd/elapsed keeps the derivative a rate.
  int dGain = elapsed > uint32_t(kd) ? 0 : int(kd / uint16_t(elapsed));
  // Multiply in 32-bit so sharp jumps (dGain * delta up to ~63,000) never overflow AVR 16-bit int.
  const int derivative = dGain * int32_t(delta) / 112;
  const int filtered = haveError ? (previousDerivative + derivative) / 2 : 0;
  previousDerivative=derivative;
  int32_t corr = int32_t(kp)*error/112 + filtered;
  int32_t limit = int32_t(maxPWM) * 2;
  return int(constrain(corr, -limit, limit));
}
Reading sense(bool diagnostic=false) {
  uint16_t mass=0;
  int32_t moment=0;
  uint8_t mask=0;
  const bool needError = diagnostic || state==Follow || state==Probe;
  for (uint8_t i=0;i<8;++i) {
    uint8_t p=reverseArray ? 7-i : i;
    // Discard first read after switching MUX channels so unbuffered IR arrays settle cleanly at 500 kHz ADC clock.
    if (fastAdcPrescaler) (void)analogRead(inputPins[p]);
    int32_t scaled=int32_t(analogRead(inputPins[p])-cal.black[p])*adcGain[p];
    uint8_t value=scaled<=0 ? 0 : scaled>=255L*4096 ? 255 : uint8_t((scaled+2048)>>12);
    uint8_t lane=1U<<i;
    if (value>=((activeMask & lane) ? lineOff : lineOn)) mask |= lane;
    if (needError && value>valueFloor) {
      uint8_t weight=value-valueFloor;
      mass+=weight;
      moment+=int32_t(weight)*(int(i)*32-112);
    }
  }
  activeMask=mask;
  return {mask,mass ? int(moment/mass) : 0};
}
bool startLine(uint8_t mask) {
  // Centre pair A3/A4, with the two outer sensors on each side off the tape.
  return (replacement ? (mask & 0x18)==0x18 : (mask & 0x18)!=0) && !(mask & 0xc3);
}
// Test 7: any of the four centre sensors on the line, outer pairs clear.
// Off-centre starts steer in; the straight launch kick still needs centre.
bool startable(uint8_t mask) {
  return replacement ? (mask & 0x3c) && !(mask & 0xc3) : startLine(mask);
}
void reportLine(Reading r) {
  Serial.print(F("Line L->R "));
  for (uint8_t i=0;i<8;++i) Serial.print((r.mask & (1U<<i)) ? '1' : '0');
  Serial.print(F(" error ")); Serial.print(r.error);
  Serial.println(startable(r.mask) ? F(" READY") : F(" CHECK alignment"));
}

// Stationary Serial Monitor setup. Each pulse needs its own command. A and B
// use the raw motor_check pins, while f uses the proposed correction. A reset,
// timeout, button press or x discards an unconfirmed change.
enum Bench : uint8_t { Off, WaitA, PulseA, ObserveA, WaitB, PulseB, ObserveB,
                      WaitForward, PulseForward, Confirm, FloorReady, FloorPulse, FloorSpin };
Bench bench=Off;
uint8_t candidate;
uint32_t benchAt;
constexpr uint16_t pulseMs=replacement ? 150 : 900;
// Shared by the dead-end turn and the short, explicitly armed floor test.
// The reversing wheel starts first, the other holds briefly then joins it.
void startReversePair(bool right, unsigned age) {
  if (age<staggerMs) drive(right ? 0 : -staggerPWM, right ? -staggerPWM : 0);
  else {
    int sp=age<staggerMs+startPulseMs ? (replay ? startPWM : deadEndKickPWM) :
           age<deadEndKickMs ? deadEndKickPWM : pivotPWM;
    if (!right) sp=-sp;
    drive(sp,-sp);
  }
}
void startBench(uint32_t now, bool floorTest=false) {
  halt();
  bench=floorTest ? FloorReady : WaitA;
  benchAt=now;
  candidate=wiring;
  if (floorTest) Serial.println(F("Clear floor. 10s: f 245>185/u left. 300ms. x/D2 stop"));
  else Serial.println(replacement ? F("Lift wheels. a/b/f 185 150ms. x/D2 stop")
                                  : F("Lift wheels. a/b/f 120 900ms. x/D2 stop"));
}
void serviceBench(uint32_t now) {
  const bool down=digitalRead(button)==LOW;
  const int cmd=Serial.available() ? Serial.read() : -1;
  if (down || cmd=='x' || now-benchAt >= (bench==FloorReady ? 10000UL : 60000UL)) {
    halt();
    bench=Off;
    if (down) {
      // Consume this entire press, including its release, so it cannot start a run.
      rawButton=pressed=ignoreRelease=true;
      changed=downAt=now;
    }
    Serial.println(F("Setup cancelled"));
    return;
  }
  // One short pulse under load using the same wiring and launch duty as D2.
  // No calibration, route writes, automatic retry or bench-map confirmation.
  if (bench==FloorReady) {
    if (now-benchAt>=300) {
      if (cmd=='f') {
        drive(forwardStartPWM,forwardStartPWM);
        bench=FloorPulse;
      } else if (replacement && cmd=='u') {
        // Wheels are already halted from Bench setup; do not clamp initial breakaway torque.
        startReversePair(false,0);
        bench=FloorSpin;
      } else return;
      benchAt=now;
    }
    return;
  }
  if (bench==FloorPulse || bench==FloorSpin) {
    if (now-benchAt>=300) {
      halt();
      bench=Off;
      Serial.println(F("Test stopped"));
    } else if (bench==FloorSpin) startReversePair(false,now-benchAt);
    else if (now-benchAt>=startPulseMs) drive(replayPWM,replayPWM);
    return;
  }
  const bool pulsing = bench==PulseA || bench==PulseB || bench==PulseForward;
  if (pulsing) {
    if (now-benchAt<pulseMs) return;
    halt();
    benchAt=now;
    if (bench==PulseForward) {
      bench=Confirm;
      Serial.println(F("Tops forward? y save/f redo/x"));
    } else {
      bench=bench==PulseA ? ObserveA : ObserveB;
      Serial.println(F("Top to sensors = fwd"));
      Serial.println(F("1 L+ 2 L- 3 R+ 4 R-. b/f/x"));
    }
    return;
  }
  if (cmd=='a') {
    drive(benchPWM,0,0,false);
    bench=PulseA;
  } else if (cmd=='b') {
    drive(0,benchPWM,0,false);
    bench=PulseB;
  } else if (cmd>='1' && cmd<='4' && (bench==ObserveA || bench==ObserveB)) {
    const bool onRight=cmd>='3', backward=cmd=='2' || cmd=='4';
    if (bench==ObserveA) {
      candidate=(onRight ? swapAB : 0) | (backward ? flipA : 0);
      bench=WaitB;
      Serial.println(F("b: test B"));
    } else if (onRight==bool(candidate & swapAB)) {
      Serial.println(F("Same wheel. b/x"));
    } else {
      if (backward) candidate|=flipB;
      bench=WaitForward;
      Serial.println(F("f: both forward"));
    }
  } else if (cmd=='f') {
    // An incomplete A/B survey must not become a saved wiring change
    // when f is repeated (the first motor-test transcript did this).
    if (bench!=WaitForward && bench!=Confirm) candidate=wiring;
    drive(benchPWM,benchPWM,candidate,useShortBrake);
    bench=PulseForward;
  } else if (cmd=='y' && bench==Confirm) {
    // Intentionally separate from calibration, route, and interrupted-run data.
    record(wiringAddress,&candidate,sizeof(candidate),wiringTag,true);
    uint8_t saved;
    if (record(wiringAddress,&saved,sizeof(saved),wiringTag,false) && saved==candidate) {
      wiring=saved;
      Serial.println(F("Setup saved"));
    } else Serial.println(F("Wiring save failed"));
    bench=Off;
  } else return;
  benchAt=now;
}

void checkStart(uint32_t now) {
  if (rawButton) { startLineCount=0; return; }
  const uint32_t delayMs=startDelayMs;
  const uint32_t age=now-pendingStartAt;
  // Sample during the existing hand-clear delay. Reserve time for slower loops.
  if (age+40 < delayMs) return;
  Reading r=sense(true);
  if (!startable(r.mask)) startLineCount=0;
  else if (startLineCount<startLineSamples) ++startLineCount;
  if (age<delayMs) return;
  if (startLineCount<startLineSamples) {
    pendingStartAt=0;
    fail(BadStart);
    reportLine(r);
    return;
  }
  startRun(now);
}
void startProbeSpin(int8_t direction, uint32_t now) {
  probeSpin=direction;
  probeSpinAt=now;
  centeredAt=0;
  drive(direction*pivotPWM,-direction*pivotPWM);
}
void tick(uint32_t now, uint32_t elapsed) {
  // Leg odometry: every mapped dry-run leg; on replay the look-ahead legs and the
  // approach into each junction (arc start is measured by distance).
  const bool countLeg = state==Probe || state==Parking ||
      (state==Follow && (!replay || (useLookAhead && legCmValid)));
  if (countLeg) {
    // Saturate implausibly long legs, so mapping can fall back without wrapping.
    int16_t effectiveDuty = forwardDuty > motorDeadbandPWM ? int16_t(forwardDuty - motorDeadbandPWM) : 0;
    // Measure the candidate separately so a saturated corridor length
    // cannot leave the robot driving indefinitely inside the white box.
    if (state==Parking || (state==Probe && broadAt)) {
      boxTravelDuty += min(elapsed,uint32_t(1000))*uint32_t(effectiveDuty);
    }
    const int32_t limit=256L*dutyMsPerCm;
    if (elapsed>uint32_t(limit/maxPWM)) legDutyMs=limit;
    else { legDutyMs+=int32_t(elapsed)*effectiveDuty; if (legDutyMs>limit) legDutyMs=limit; }
  }
  Reading r=sense();
  // Test 12: wheels driven but the array sees the same picture for stuckMs.
  // Without encoders the leg would grow to 255 cm and fake a dead end.
  if (replacement && state==Follow && forwardDuty) {
    if (r.mask!=stillMask || abs(r.error-stillErr)>2) { stillMask=r.mask; stillErr=r.error; stillSince=now; }
    else if (now-stillSince>=stuckMs) { fail(Stuck); return; }
  } else stillSince=now;
  bool center=r.mask & 0x18;
  bool left=(r.mask & 0x03)==0x03, right=(r.mask & 0xc0)==0xc0;
  const bool broad = r.mask==0xff;
  // All state thresholds fit 16 bits. Saturate on long straights so
  // a long leg can never re-trigger the launch pulse after 65 seconds.
  uint16_t age=min(now-stateAt,30000UL);
  // Both flanks are still on the crossing even when one inner tip
  // flickers off. Test 9 showed 255 -> 225 -> 247 on a stalled bar.
  const bool spanning=loadedTrial() && (r.mask & 3) && (r.mask & 0xc0);
  if (state==AlignJunction) {
    // Back out only the estimated overshoot using pivotPWM so loaded N20s overcome static friction.
    backTarget-=int32_t(elapsed)*(pivotPWM-motorDeadbandPWM);
    if (backTarget<=0 && spanning) fail(BarBlocked);
    else if (backTarget<=0) choose(sawLeft,throughJunction,sawRight,now);
    else if (age>=turnTimeoutMs) fail(BackTimeout);
    else drive(-pivotPWM,-pivotPWM);
    return;
  }
  if (state==Parking) {
    // Carry the last clean strip-speed estimate into the shallow practice
    // goal. No new trailing edge is available while driving over the box.
    const uint32_t target=shortPracticeBox ? finishDuty*recentProbeMs/probeMs : finishDuty;
    // After a prolonged full bar the odometry can overstate travel.
    // Confirm the partial reading for settleMs before taking action.
    // Once clearing, never count a return to 255 as a finished route.
    if (loadedTrial() && narrowAt) {
      if (now-narrowAt>=clearBarMs) { fail(BarBlocked); return; }
      if (spanning || left || right) probeClearAt=0;
      else if (!probeClearAt) probeClearAt=now;
      if (!probeClearAt || now-probeClearAt<settleMs) return;
      // The trailing edge is a fresh position fix on a 30 mm bar.
      // Keep the original votes. Finish the remaining 51 mm of axle
      // approach in Probe before deciding whether straight exists.
      legDutyMs=probeStartDuty+int32_t(stripMs)*probeDuty;
      state=Probe;
      stateAt=now;
      alignMs=probeMs;
      broadAt=narrowAt=probeClearAt=centeredAt=0;
      centerHistory=0;
      haveError=false;
      driftSide=0;
      drive(probePWM,probePWM);
      return;
    }
    if (broad) {
      blankAt=0;
      if (boxTravelDuty>=target) finish(now);
      return;
    }
    if (!blankAt) blankAt=now;
    if (now-blankAt<settleMs) return;
    if (spanning) {
      narrowAt=now;
      probeClearAt=0;
      drive(launchPWM,launchPWM);
      return;
    }
    // On a short box a fast approach can reach the far edge of the goal before
    // the stop estimate. Never apply this exception to a continuing line.
    if (shortPracticeBox && !r.mask && boxTravelDuty>=7UL*dutyMsPerCm &&
        (!replay || stepIndex==route.length)) {
      finish(now);
      return;
    }
    throughJunction=center;
    if (center && replay && stepIndex>=route.length) {
      follow(now);
      drive(probePWM,probePWM);
      return;
    }
    const int32_t alignmentDuty=int32_t(probeMs)*(probePWM-motorDeadbandPWM);
    const int32_t alignedLeg=probeStartDuty+alignmentDuty;
    backTarget=legDutyMs-alignedLeg;
    legDutyMs=alignedLeg;
    if (throughJunction && replay && stepIndex<route.length && route.at(stepIndex)==Straight) {
      choose(sawLeft,true,sawRight,now);
      return;
    }
    if (backTarget<=0) choose(sawLeft,throughJunction,sawRight,now);
    else {
      state=AlignJunction;
      stateAt=now;
      drive(-pivotPWM,-pivotPWM);
    }
    return;
  }
  if (state==BackOff) {
    // Reverse to where the box was first seen, then turn back into the corridor.
    backTarget-=int32_t(elapsed)*(probePWM-motorDeadbandPWM);
    if (backTarget<=0) {
      course.depart(Back);
      legDutyMs=0;
      startTurn(Back,false,false,now,false);
    } else if (age>turnTimeoutMs) fail(BackTimeout);
    else drive(-probePWM,-probePWM);
    return;
  }
  if (replacement && brakingPivot && state==Follow) {
    if (age<(replay ? pivotBrakeMs : trialAfterMs)) return;
    follow(now);
    relaunching=true;
    exitPending=left || right;
    // Re-read the settled bar before accelerating. If the stripe drifted
    // during the pause, fall through to steering instead of a blind kick.
    if (startLine(r.mask) && abs(r.error)<=22) {
      const int kick=replay ? startPWM : trialExitPWM;
      drive(kick,kick);
      return;
    }
    age=0;
  }
  if (state==Pivot) {
    // Stop over the junction or tape tip before reversing a wheel.
    // Keep the brake out of measured pivot times and reacquisition votes.
    if (replacement && brakingBeforeTurn) {
      const unsigned wait=replay ? pivotBrakeMs : trialBeforeMs-(junctionPaused ? junctionPauseMs : 0);
      if (age<wait) return;
      brakingBeforeTurn=false;
      stateAt=now;
      age=0;
      // The brake already brought both outputs to zero. Start voting now.
    }
    if (!center) {
      if (gapTicks < 255) ++gapTicks;
    } else if (gapTicks < gapMinTicks) {
      gapTicks = 0;
    }
    // The next line after a missed quarter can be the incoming corridor.
    // Never report a full reversal as a successful quarter-turn.
    const bool lineHit = (r.mask & 0x18)==0x18 && !(left && right);
    const unsigned backLimit=deadEndTurn ? (replay ? deadEndTurnMaxMs : trialDeadEndMaxMs) : backMaxMs;
    if (age>(turning==Back ? backLimit : quarterMaxMs) &&
        !(replacement && turning!=Back && age<=blankSweepMs &&
          !(r.mask & (pivotRightSpin ? 7 : 0xe0)))) {
      // Test 3: 0x07 just before timeout on a left. Only track a stripe
      // already present in the previous frame after the bounded blank sweep.
      const uint8_t side=pivotRightSpin ? 0xe0 : 0x07;
      const bool arriving=(lastMask & side) && (r.mask & (side | 0x18)) &&
                          !(r.mask & (pivotRightSpin ? 7 : 0xe0));
      // Test 4: 3 -> 7 -> 12 was still converging on the left at
      // 585 ms. The final allowance requires the inside tip on tape.
      const bool nearCentre=r.mask & (pivotRightSpin ? 0x10 : 0x08);
      const unsigned extra=loadedTrial() ? trialQuarterGraceMs : quarterGraceMs;
      const unsigned limit=quarterMaxMs+extra+(nearCentre ? centreGraceMs : 0);
      if (!replacement || turning==Back || age>limit ||
          gapTicks<gapMinTicks || !(arriving || (lineHit && (centeredAt || (lastMask & 0x18))))) {
        fail(TurnTimeout); return;
      }
    }
    lastMask=r.mask;
    if (inArc) {
      if (age>=arcMinMs && center && !left && !right) {
        if (!centeredAt) centeredAt=now;
        if (now-centeredAt>=settleMs) {
          // The arc leaves the axle ~arcExitCm along the new corridor.
          legDutyMs=int32_t(arcExitCm)*dutyMsPerCm;
          follow(now);
          drive(runReplayPWM,runReplayPWM);
        }
      } else centeredAt=0;
      return;
    }
    // Keep soft-reversal ramp updated while pivoting.
    {
      // Restore the tested pivot speed well before the first legal lock.
      int magnitude=!replacement && fastRun && replay && turning!=Back && age<turnBoostMs
                          ? turnBoostPWM : pivotPWM;
      if (replacement && turning!=Back && (!lineHit || gapTicks<gapMinTicks)) {
        // Begin the breakaway pulse after the stationary brake.
        // Boost only while bare floor remains so slow turns finish before timeout.
        if (age<(replay ? startPulseMs : trialPivotPulseMs))
          magnitude=replay ? startPWM : deadEndKickPWM;
        else if (!r.mask && ((age>=quarterAssistMs && age<quarterAssistMs+startPulseMs) ||
                             (!replay && age>=quarterMaxMs && age<quarterMaxMs+startPulseMs)))
          magnitude=deadEndKickPWM;
      }
      if (deadEndTurn) {
        if (r.mask) backSawTape=true;
        if (age<deadEndKickMs && !backSawTape) {
          startReversePair(pivotRightSpin,age);
          return; // Earlier than backMinMs, no lock is possible.
        }
      }
      // Final Test 1 hit the return stripe during the late 230 PWM boost.
      // Ease before arrival, then crawl on the first tip. The centre pair
      // still decides when to stop, after any intermediate arm is skipped.
      if (replacement && turning==Back && !skipPivotExit && age>=backMinMs && age<backRestoreMs) {
        if (r.mask) magnitude=trialWheelTarget;
        else if (age>=backEaseMs) magnitude=backEasePWM;
      }
      // Brake during confirmation, rather than accelerating for another
      // settleMs after both tips hit. Keep sweeping past intermediate exits.
      const bool wrongSide=(r.mask & (pivotRightSpin ? 7 : 0xe0))!=0;
      if (replacement && !skipPivotExit && lineHit && gapTicks>=gapMinTicks &&
          age>=(turning==Back ? backMinMs : quarterMinMs)) magnitude=0;
      else if (replacement && turning!=Back && (r.mask & 0x3c) && !wrongSide &&
               gapTicks>=gapMinTicks && age>=quarterMinMs) {
        // Ease into the first incoming inner tip even on a late turn.
        // Restore torque only if it hangs there for 90 ms without locking.
        if (!probeSpinAt) probeSpinAt=now;
        magnitude=(age<quarterMaxMs || now-probeSpinAt<90) ? trialWheelTarget : launchPWM;
      } else if (replacement && turning!=Back && !r.mask) {
        probeSpinAt=0;
      }
      int speed=pivotRightSpin ? magnitude : -magnitude;
      drive(speed,-speed);
    }
    if (skipPivotExit) {
      if (gapTicks>=gapMinTicks && age>=quarterMinMs && center && !left && !right) {
        if (!centeredAt) centeredAt=now;
        if (now-centeredAt>=settleMs) passedSideLine=true;
      } else centeredAt=0;
      if (passedSideLine && !center) {
        passedSideLine=skipPivotExit=false;
        gapTicks=0;
        centeredAt=0;
      }
      return;
    }
    // Stop near the middle of the new strip. A2/A5 on their own, or the
    // first centre tip brushing the tape at ~45 degrees, are not a lock.
    // One outer pair may still see the old branch on a compact junction.
    if (gapTicks>=gapMinTicks && age>=(turning==Back ? backMinMs : quarterMinMs) && lineHit) {
      if (!centeredAt) centeredAt=now;
      if (now-centeredAt>=settleMs) {
        if (replacement) drive(0,0);  // TB6612 short brake before serial output
        if (replacement && turning!=Back) preferLeftBack=!pivotRightSpin;
        if (!replay) notePivot(uint16_t(age));
        legDutyMs=0;
        follow(now);
        if (replacement) brakingPivot=true;
        else {
          int sp = replay ? runReplayPWM : probePWM;
          drive(sp,sp);
        }
      }
    } else centeredAt=0;
    return;
  }
  // During a side search a single tip can brush the line and vanish
  // again. Keep the original direction and timeout until both centre
  // tips agree. Otherwise that brush turns the next gap into a dead end.
  const bool searching=replacement && state==Follow && loggedSearch &&
                       now-blankAt>=lineRecoveryMs;
  // A long one-way sweep following a complete loss at the outer pair
  // can finish a real corner while still in Follow (Test 11, run 3).
  // Require that same pair to re-enter before both centres settle.
  if (searching && !center && (previousError<0 ? left && !right : right && !left))
    edgeReturned=true;
  if (searching && (r.mask & 0x18)==0x18 && !left && !right) {
    drive(0,0);
    if (!centeredAt) centeredAt=now;
    if (now-centeredAt>=settleMs) {
      const uint16_t sweep=uint16_t(now-blankAt-lineRecoveryMs);
      if (edgeLost && edgeReturned && sweep>=cornerRecoveryMs && sweep<lineSearchMs) {
        choose(previousError<0,false,previousError>0,now,sweep);
        return;
      }
      follow(now);
      brakingPivot=true;
    }
    return;
  }
  if (searching) centeredAt=0;
  // A V or a skewed T can show two separated line groups with a black
  // centre. Require both groups in two frames so one noisy edge cannot turn us.
  const bool split=!center && (r.mask&7) && (r.mask&0xe0) &&
                   !(lastMask&0x18) && (lastMask&7) && (lastMask&0xe0);
  if (center) lastCenterAt=now;
  // A single outer sensor can be the entire remaining view of a corner.
  // Require the same sensor on consecutive frames. With the centre still on,
  // keep the pair requirement to avoid turning on a slightly offset straight.
  // Require all four inner sensors (A2..A5) off tape before treating an outer
  // edge as a sharp 90 deg corner, so straight-line wobbles stay in PD control.
  bool weakLeft=!(r.mask & 0x3c) && (r.mask & lastMask & 3);
  bool weakRight=!(r.mask & 0x3c) && (r.mask & lastMask & 0xc0);
  if (replay && state==Follow) {
    // Reacquiring tape after a fast arc can put a lone sensor on the
    // outside edge. Use the stored turn and its approach distance.
    bool nearTurn=stepIndex<route.length;
    if (nearTurn && legCmValid && stepIndex<CourseMap::capacity) {
      const int length=legCm[stepIndex];
      nearTurn=int(legCmNow())+12+length/5>=length;
    }
    weakLeft=weakLeft && nearTurn && route.at(stepIndex)==Left;
    weakRight=weakRight && nearTurn && route.at(stepIndex)==Right;
  }
  // Require both outer sensors while centred so a wide strip or glossy tape
  // edge on one tip cannot falsely trigger Probe or invent a phantom branch.
  bool leftSeen=split || (left && (lastMask & 3)==3) || weakLeft;
  bool rightSeen=split || (right && (lastMask & 0xc0)==0xc0) || weakRight;
  if (replacement && state==Follow && !split) {
    // Test 2: a narrow stripe migrating 28 -> 14 -> 7 after a U-turn
    // was counted as an exit. Keep steering into that same stripe until
    // it recentres. A fresh extension across both centre tips, or a
    // separate arm on the other side, still starts a probe immediately.
    if ((r.mask & 0x18)==0x18 || abs(r.error)<24) driftSide=0;
    // A fast sweep after braking can jump straight to 240 or 15,
    // skipping the intermediate inner-only frame. Keep that stripe in
    // steering control until it centres or a wider junction appears.
    else if (abs(r.error)>=36 && ((!left && !right && (r.mask & 0x18)) ||
             // Final Test 1. A four-tip stripe can still drift 30 -> 15
             // well after launch. Keep single tips available for corners.
             (relaunching && age<exitDriftMs && (center || age<postTurnBlankMs+launchStraightMs) &&
              (!(r.mask & 0xf0) || !(r.mask & 0x0f)))))
      driftSide=r.error<0 ? -1 : 1;
    if (driftSide<0 && !(r.mask & 0xf0)) leftSeen=false;
    if (driftSide>0 && !(r.mask & 0x0f)) rightSeen=false;
  }
  // The 31 -> 15 -> 7 sequence just after the third pivot in Test 2
  // was a displaced stripe, not a left turn four centimetres later.
  bool allowJunction = age>=(loadedTrial() && relaunching ? trialExitBlankMs : postTurnBlankMs);
  // A stripe still under an outside pair at release (31 -> 63 or
  // 240 -> 248) is not another arm. Re-arm on clearance, a full
  // crossing, or an off-centre corner after the exit guard.
  if (replacement && state==Follow && exitPending) {
    if ((!left && !right) || broad || ((replay || !center) && age>=exitClearMs)) exitPending=false;
    else allowJunction=false;
  }
  if (replay && useLookAhead && legCmValid && stepIndex<CourseMap::capacity && legCm[stepIndex]>0) {
    // Ignore junction-like marks over the first part of a known leg. Side sensors
    // see the next junction ~8 cm before the axle reaches it, so stop gating
    // 11 cm before the stored leg end even if odometry runs a little long.
    uint8_t leg=legCm[stepIndex];
    uint8_t minBlankCm = uint8_t((uint16_t(leg)*2)/5);
    if (minBlankCm>8) minBlankCm=8;
    if (leg<=11) minBlankCm=0;
    else if (minBlankCm>leg-11) minBlankCm=leg-11;
    if (legDutyMs < int32_t(minBlankCm)*dutyMsPerCm) allowJunction=false;
  }
  if (state==Follow && !searching && allowJunction && (split || now-lastCenterAt<=cornerWindowMs) && (leftSeen || rightSeen)) {
    state=Probe;
    stateAt=now;
    age=0;
    sawLeft=sawRight=false;
    leftVotes=rightVotes=0;
    broadAt=centeredAt=narrowAt=probeClearAt=0;
    centerHistory=0;
    alignMs=0;
    probeStartDuty=legDutyMs;
    passingStraight = replay && stepIndex<route.length && route.at(stepIndex)==Straight;
    guideThrough=replacement && (replay ? passingStraight : mapActive && course.expectsExit(Straight));
    probeSpin=0;
    slowReturn=false;
    driftSide=0;
  }
  if (replacement && state==Follow && !blankAt && r.mask) {
    if (center || !allowJunction || !driftSide) edgeLost=false;
    else if ((left && lastMask==3) || (right && lastMask==192)) edgeLost=true;
    edgeReturned=false;
  }
  lastMask=r.mask;
  if (state==Probe) {
    if (replacement && probeSpin) {
      // Keep the measured leg and the branch votes fixed while correcting
      // heading. A disappearing line is not a confirmed straight exit.
      const uint32_t spinMs=now-probeSpinAt;
      const bool locked=(r.mask & 0x18)==0x18 && !left && !right;
      // Test 7: 7 -> 14 reached the near centre tip at the old cutoff.
      // A contiguous pair on the approach side earns bounded extra time.
      // Never promote a single tip, bare floor or a split to a lock.
      const bool near=probeSpin<0 ? (r.mask & 0xfc)==0x0c : (r.mask & 0x3f)==0x30;
      if (spinMs>=probeRecenterMs+probeCentreGraceMs ||
          (spinMs>=probeRecenterMs && !near && !locked)) {
        fail(LostSide); return;
      }
      if (locked) {
        drive(0,0);
        if (!centeredAt) centeredAt=now;
        if (now-centeredAt>=settleMs) {
          choose(sawLeft,true,sawRight,now);
          if (state==Follow) { drive(0,0); brakingPivot=true; }
        }
      } else {
        centeredAt=0;
        const int sp = spinMs<18+startPulseMs ? startPWM : pivotPWM;
        drive(probeSpin*sp,-probeSpin*sp);
      }
      return;
    }
    centerHistory=((centerHistory<<1) | center) & 7;
    // The side votes belong to the moving crossing. Freeze them while
    // braking and use fresh centre samples for the straight decision.
    if (replacement && junctionPaused) {
      if (age>=junctionPauseMs) {
        choose(sawLeft,centerHistory==3 || centerHistory>=5,sawRight,now);
        if (state==Follow) {
          relaunching=true;
          exitPending=left || right;
        }
      }
      return;
    }
    // Test 6: on a known through corridor, 254 -> 15 -> 7 is a
    // right branch followed by the outgoing stripe sliding left.
    // A narrow stripe alone cannot add the opposite arm.
    const bool guidedReturn=guideThrough && !replay;
    // Test 10: on the way back to a known T, a long all-tape
    // reading can mean slow wheels on the bar. It is not another
    // finish. Require the mapped side to have been seen here too.
    if (guidedReturn && loadedTrial() && !slowReturn && age>=slowBarMs &&
        (broad || (age>=2*stripMs && spanning))) {
      const bool knownLeft=course.expectsExit(Left);
      const bool knownRight=course.expectsExit(Right);
      if (knownLeft!=knownRight && (knownLeft ? sawLeft : sawRight)) {
        sawLeft=knownLeft;
        sawRight=knownRight;
        slowReturn=true;
        narrowAt=centeredAt=0;
      }
    }
    if (replacement && slowReturn) {
      // Freeze the side votes and cap this probe at one axle approach.
      // Wheel duty during a stall is not extra corridor length.
      const int32_t alignedLeg=probeStartDuty+int32_t(probeMs)*probeDuty;
      if (legDutyMs>alignedLeg) legDutyMs=alignedLeg;
      // A single tip can flicker off for the entire crossing (254).
      // Start the rolling correction only at separation or a clear side.
      if (!narrowAt && (split || !spanning)) narrowAt=now;
      const bool late=age>=returnLimitMs || (narrowAt && now-narrowAt>=returnRollMs);
      // When the returning stripe separates from the known arm, steer
      // toward the opposite group with both wheels still pulling. Once
      // only one group remains, follow it on either side of the bar.
      int8_t side=0;
      if (split) {
        if (sawRight && (r.mask & 6)==6) side=-1;
        if (sawLeft && (r.mask & 0x60)==0x60) side=1;
      } else if (r.mask && !(r.mask & 0xf0)) side=-1;
      else if (r.mask && !(r.mask & 0x0f)) side=1;
      if (late || !r.mask) {
        if (!spanning && (side || (!r.mask && driftSide))) {
          startProbeSpin(side ? side : driftSide,now);
        } else fail(BarBlocked);
        return;
      }
      driftSide=side;
      const bool locked=(r.mask & 0x18)==0x18 && !(r.mask & 0xc3);
      if (locked) {
        if (!centeredAt) centeredAt=now;
        if (now-centeredAt>=settleMs && age>=probeMs) {
          choose(sawLeft,true,sawRight,now);
          return;
        }
      } else centeredAt=0;
      const int bias=side*(launchPWM-trialWheelTarget);
      drive(launchPWM+bias,launchPWM-bias);
      return;
    }
    if (guidedReturn) {
      // Test 8: 254 -> 143 -> 7 can include a short 63 or 255
      // between telemetry samples. Four votes then invent a left.
      // Trust a new arm on a known through junction only if both
      // ends stay connected across the bar for most of one strip.
      // broadAt resets on every non-full frame. First visits and
      // previously mapped arms still use the normal side votes.
      const bool fullCross=broad && broadAt && now-broadAt>=returnCrossMs;
      if (!fullCross) {
        if (leftSeen && !course.expectsExit(Left)) leftSeen=false;
        if (rightSeen && !course.expectsExit(Right)) rightSeen=false;
      }
      if (sawRight && !(r.mask & 0xe0)) leftSeen=false;
      if (sawLeft && !(r.mask & 0x07)) rightSeen=false;
    }
    // Count independent sightings during this crossing. Keep both genuine
    // branches on a skewed cross even if one stays visible much longer.
    if (leftSeen && leftVotes < sideFrames) ++leftVotes;
    if (rightSeen && rightVotes < sideFrames) ++rightVotes;
    sawLeft = leftVotes == sideFrames;
    sawRight = rightVotes == sideFrames;
    // Brake from the first confirmed pair. Continue polling the
    // sensors, button and serial service. Do not count stopped time
    // as forward travel or repeat the pulse after leaving Parking.
    if (loadedTrial() && !alignMs && age<edgeBrakeMs) {
      drive(0,0);
      return;
    }
    const bool arcNext = replay && arcsOn && !passingStraight && stepIndex<route.length &&
                         (route.at(stepIndex)==Left || route.at(stepIndex)==Right);
    // Accelerate only the approach to a mapped 90-degree replay turn.
    // A straight, U-turn or final box still uses the original probe profile.
    const bool fastTurn=!replacement && fastRun && replay && !arcNext && stepIndex<route.length &&
                        stepIndex<CourseMap::capacity && legCm[stepIndex]!=0 &&
                        (route.at(stepIndex)==Left || route.at(stepIndex)==Right);
    const unsigned window=fastTurn ? approachMs : probeMs;
    const uint32_t sinceEdge=uint32_t(legDutyMs-probeStartDuty);
    const uint32_t targetDuty=uint32_t(alignMs ? alignMs : window)*approachDuty;
    const int approach=fastTurn && sinceEdge+approachBrakeDuty<targetDuty
                     ? turnApproachPWM : loadedTrial() ? trialFollowPWM : probePWM;
    // A known return T can narrow from 248 to 240 to 224 as the
    // straight stripe slides right. Once past the bar, steer into that
    // stripe instead of driving blind until the outside pair clears.
    // On a return the stripe can drift to either edge, regardless of
    // which side had the branch. Keep steering without adding votes.
    const bool offset=guideThrough && age>=window/2 && r.mask &&
        (((sawRight || (guidedReturn && sawLeft)) && !(r.mask & 0x0f)) ||
         ((sawLeft || (guidedReturn && sawRight)) && !(r.mask & 0xf0)));
    // If the stripe runs off the edge just before axle alignment,
    // remember which way to centre it. A blank never counts as tape.
    if (guidedReturn && r.mask)
      driftSide=offset && !center ? ((r.mask & 0xf0) ? 1 : -1) : 0;
    // Test 9: the loaded wheels slowed to a crawl on the second bar.
    // Keep both wheels pulling while *all eight* sensors see tape.
    // Use the normal probe speed to steer after leaving the bar.
    const int across=loadedTrial() ? mappingPWM : approach;
    if (offset) {
      haveError=false;
      steer(probePWM,r.error);
    } else if (broad && broadAt && now-broadAt>=verifyAfterMs) {
      const uint32_t phase=now-broadAt-verifyAfterMs;
      const int bend=phase>=4*sweepMs ? 0 : (phase<sweepMs || phase>=3*sweepMs) ? sweepPWM : -sweepPWM;
      drive(across+bend,across-bend);
    } else if (broad) {
      drive(across,across);
    } else if (passingStraight) {
      if (center && !left && !right) {
        int delta = haveError ? r.error - previousError : 0;
        int correction = pdCorrection(r.error, delta, elapsed);
        haveError = true;
        previousError = r.error;
        steer(runReplayStraightPWM, correction);
      } else {
        // Hold heading straight across 1-sided T-branches rather than steering into the branch.
        haveError = false;
        drive(runReplayStraightPWM, runReplayStraightPWM);
      }
    } else if (arcNext) {
      drive(arcApproachPWM,arcApproachPWM);
    } else if (center && !left && !right) {
      int delta = haveError ? r.error - previousError : 0;
      int correction = pdCorrection(r.error, delta, elapsed);
      haveError = true;
      previousError = r.error;
      steer(approach, correction);
    } else {
      haveError = false;
      previousError = 0;
      drive(approach,approach);
    }
    if (broad) {
      // The box node sits where the axle was when the box was first seen.
      narrowAt=0;
      if (!broadAt) { broadAt=now; boxLegDuty=legDutyMs; boxTravelDuty=0; }
      if (boxTravelDuty>=confirmDuty) {
        if (!replay && exploreMode && completeMap && mapActive && !course.atGoal())
          mapActive=course.arrive(0,uint16_t(boxLegDuty<=0 ? 0 : (boxLegDuty+dutyMsPerCm/2)/dutyMsPerCm),true);
        uint32_t used=now-startedAt;
        if (!replay && exploreMode && !checkpointRun && !goalSaved && mapActive && course.atGoal() &&
            used+used/2 < dryBudgetMs && course.worthExploring()) {
          // Save the route found so far, then look for a shorter one if time allows.
          // Stop first: EEPROM writes block for up to ~0.35 s.
          halt();
          goalSaved=saveRoute(true);
          if (!goalSaved) { fail(SaveFailed); return; }
          digitalWrite(red,HIGH);
          state=BackOff;
          backTarget=legDutyMs-boxLegDuty;
          stateAt=lastTick=millis();  // exclude the stationary EEPROM write from reverse travel
          drive(-probePWM,-probePWM);
          return;
        }
        state=Parking;
        narrowAt=0;
        stateAt=lastTick=millis();
        blankAt=0;
        drive(parkPWM,parkPWM);
        return;
      }
    } else {
      // After a prolonged white crossing, let the outgoing readings replace
      // the all-tape history before deciding whether straight exists.
      if (broadAt && now-broadAt>=verifyAfterMs) narrowAt=now;
      broadAt=0;
      if (narrowAt && now-narrowAt<settleMs) return;
    }
    // A verified straight replay exit skips the slowdown and axle-alignment wait.
    if (passingStraight && (sawLeft || sawRight) && center && !left && !right) {
      if (!centeredAt) centeredAt=now;
      if (now-centeredAt>=settleMs) {
        ++stepIndex;
        // The axle is still ~straightPassLagCm short of the junction centre.
        legDutyMs=-int32_t(straightPassLagCm)*dutyMsPerCm;
        follow(now,true);
        return;
      }
    } else centeredAt=0;
    if (arcNext && !broad) {
      int32_t since=legDutyMs-probeStartDuty;
      const int32_t startAt=int32_t(arcStartMm)*dutyMsPerCm/10;
      if (since>=startAt && since<startAt+int32_t(dutyMsPerCm)) {
        Turn move = route.at(stepIndex);
        // If the stored side has not been seen yet, wait; past the window the
        // axle-aligned pivot below decides (and checks the exit) instead.
        if ((move==Left && sawLeft) || (move==Right && sawRight)) {
          ++stepIndex;
          legDutyMs=0;
          startTurn(move,sawLeft,sawRight,now,true);
          return;
        }
      }
    }
    if (left || right) probeClearAt=0;
    else if (!probeClearAt) probeClearAt=now;
    const bool clear=probeClearAt && now-probeClearAt>=settleMs;
    if (clear && !alignMs && !passingStraight && !arcNext && (sawLeft || sawRight)) {
      // The first side reading is the leading edge, not the centre.
      // Project the axle arrival from the time taken to cross one strip.
      // A skewed or wide bar can extend the pulse (Test 12). On the
      // replacement pair use clean crossings to shorten the approach
      // only. Never extrapolate a long pulse into a later pivot.
      // Express the observed width in equivalent probe milliseconds.
      // Using wall time alone would turn early on a faster full bar.
      // The wheels can coast across most of a narrow bar while braking.
      // Bound the inferred trial speed so small width changes cannot
      // jump the stop point by a full strip. Only powered motion counts
      // toward the axle travel target below.
      uint32_t span=probeClearAt-stateAt;
      if (loadedTrial() && span>edgeBrakeMs/2) span-=edgeBrakeMs/2;
      uint32_t estimate=span*(sensorLeadMm+lineWidthMm/2)/lineWidthMm;
      if (loadedTrial()) estimate=constrain(estimate,window*4UL/5,window);
      if (estimate>=(replacement ? window*2UL/3 : window*3UL/4) &&
          estimate<=(replacement ? window : window*5UL/4)) {
        alignMs=uint16_t(estimate);
        if (!fastTurn) recentProbeMs=(recentProbeMs+alignMs)/2;
      } else alignMs=replacement ? recentProbeMs : window;
    }
    // After braking the elapsed time no longer predicts axle position.
    // Integrate actual forward PWM, retaining a timeout for saturated odometry.
    const bool aligned=fastTurn || loadedTrial()
        ? (sinceEdge+uint32_t(approachLeadMs)*approachDuty>=targetDuty || age>=probeMs+200)
        : age+(replacement && replay ? replayLeadMs : approachLeadMs)>=(alignMs ? alignMs : probeMs);
    if (aligned && !center && (offset || (guidedReturn && driftSide))) {
      startProbeSpin(offset ? ((r.mask & 0xf0) ? 1 : -1) : driftSide,now);
      return;
    }
    // Brake at estimated axle arrival even if one side pair lingers.
    // Never roll the extra 200 ms just to clear that pair. A spanning
    // bar may still be the finish and must keep its width check.
    if (replacement && !replay && aligned && !spanning && !broad && (sawLeft || sawRight)) {
      drive(0,0);
      junctionPaused=true;
      stateAt=now;
      return;
    }
    if (aligned && !broad && (clear || age>=probeMs+200)) {
      if (spanning && !clear) { fail(BarBlocked); return; }
      // One noisy centre sample at axle alignment must not change the map.
      bool straight=centerHistory==3 || centerHistory>=5;
      if (!sawLeft && !sawRight && straight) {
        // A short reflection triggered the probe along a continuous line.
        // Preserve corridor distance and leave the saved route index alone.
        follow(now);
        drive(probePWM,probePWM);
        return;
      }
      if (replay && stepIndex>=route.length && straight && narrowAt) {
        // A wide stripe on the final leg must not consume an extra route step.
        follow(now);
        drive(probePWM,probePWM);
      } else choose(sawLeft,straight,sawRight,now);
    }
    return;
  }
  if (!r.mask || searching) {
    straightSince=0;
    haveError=false;
    if (!blankAt) blankAt=now;
    uint32_t blank=now-blankAt;
    if (blankAt-startedAt<startGuardMs) {
      // A brief tape joint can clear. A missing start line must never launch
      // either the dead-end U-turn or the side-search pivot.
      if (blank>=startLossMs) fail(LostStart);
      else drive(probePWM,probePWM);
      return;
    }
    if (abs(previousError)>68) {
      if (!loggedSearch) {
        loggedSearch=true;
        centeredAt=0;
        logEvent('L', previousError>=0 ? 1 : 0, uint8_t(min(abs(previousError), 255)), legCmNow());
      }
      // A line which slid off the outer edge is weak evidence for a dead end:
      // arc toward the last sighting, then pivot that way, then give up.
      if (blank<lineRecoveryMs) {
        int bias=replacement ? min(maxPWM-probePWM,probePWM-minFollowPWM) : probePWM/2;
        int steer=previousError>0 ? bias : -bias;
        drive(probePWM+steer,probePWM-steer);
      } else if (blank<lineRecoveryMs+lineSearchMs) {
        // Test 13: search slowly in the dry run so a thin line is not swept past.
        const int look=replay ? pivotPWM : recenterPWM;
        int sp=previousError>0 ? look : -look;
        drive(sp,-sp);
      } else if (blank<lineRecoveryMs+lineSearchMs+(replacement ? 550 : 350)) {
        // One bounded sweep back in case the first search overshot the tape.
        const int searchPWM=replacement ? (replay ? pivotPWM : recenterPWM) : probePWM;
        const int sp=previousError>0 ? -searchPWM : searchPWM;
        drive(sp,-sp);
      } else fail(LostSide);
    } else {
      drive(probePWM,probePWM);
      if (blank>=deadEndMs) choose(false,false,false,now);
    }
    return;
  }
  blankAt=0;
  loggedSearch=false;
  // Launch at the bench-tested duty. Preserve the ordinary ramp duration
  // and use the normal cornering speed once the start is behind us.
  const bool launching=now-startedAt<=straightRampMs;
  const bool reducedTrial=replacement && !replay && !fastRun;
  const int baseMin=reducedTrial ? reducedTrialPWM :
      launching && !replacement ? launchPWM : (replay ? runReplayPWM : learnPWM);
  const int baseMax=reducedTrial ? reducedTrialPWM : replay ? runReplayStraightPWM : learnStraightPWM;
  int delta=haveError ? r.error-previousError : 0;
  int base=baseMin;
  // One noisy off-centre tick must not drop the speed ramp.
  bool steady=center && !left && !right && abs(r.error)<=22 && abs(delta)<=12;
  if (steady) straightMiss=0;
  else if (straightMiss<255) ++straightMiss;
  if (straightMiss>=straightMissTicks) straightSince=0;
  else if (steady && !straightSince) straightSince=now;
  if (straightSince) {
    uint32_t held=now-straightSince;
    base=held>=straightRampMs ? baseMax : baseMin+int(int32_t(held)*(baseMax-baseMin)/straightRampMs);
    // Give a trial time to settle after each turn. Drop the extra duty
    // immediately when the centre or steering confidence is lost.
    if (fastRun && !replay && steady && held>cruiseDelayMs) {
      const unsigned ramp=unsigned(min(held-cruiseDelayMs,uint32_t(cruiseRampMs)));
      base+=int(uint32_t(ramp)*(trialCruisePWM-learnStraightPWM)/cruiseRampMs);
    }
  }
  const bool lastLeg=replacement && stepIndex==route.length;
  if (replay && useLookAhead && legCmValid && stepIndex<CourseMap::capacity &&
      (lastLeg || (stepIndex<route.length && route.at(stepIndex)!=Straight)) && legCm[stepIndex]>0) {
    int32_t travelledCm=legDutyMs/int32_t(dutyMsPerCm);
    const int remaining=legCm[stepIndex]-int(travelledCm);
    if (remaining<=lookAheadBrakingCm && base>(replacement ? centeredApproachPWM : runReplayPWM)) {
      int limit=runReplayPWM;
      // Graduated braking into the last leg's goal also. The stored
      // goal distance already ends at the leading edge of the box.
      if (fastRun && (replacement || steady) && (lastLeg || route.at(stepIndex)!=Back)) {
        limit=centeredApproachPWM;
        if (remaining>approachLimitCm)
          limit+=(runReplayStraightPWM-centeredApproachPWM)*(remaining-approachLimitCm)/
                 (lookAheadBrakingCm-approachLimitCm);
      }
      base=min(base,limit);
    }
  }
  int correction=pdCorrection(r.error, delta, elapsed);
  haveError=true;
  previousError=r.error;
  if (replacement && (relaunching ? age<(replay ? exitPulseMs : trialExitPulseMs) : now-startedAt<startPulseMs) &&
      startLine(r.mask) && abs(r.error)<=22) {
    const int kick = relaunching ? (replay ? startPWM : trialExitPWM) : (replay ? forwardStartPWM : trialExitPWM);
    // Test 9: a blind straight kick carried any leftover turn angle off the
    // line. The dry-run restart kick now steers.
    if (relaunching && !replay) steer(kick,correction);
    else drive(kick,kick);
  } else if (now-startedAt<launchStraightMs && startLine(r.mask)) drive(launchPWM,launchPWM);
  else {
    // After a pivot, hold the inside wheel for a short correction if
    // momentum has carried the stripe off centre. Rolling both wheels
    // forward here can hide the next branch on a short leg.
    if (replacement && relaunching && age<220 && !center && (left!=right)) {
      const int rc=replay ? pivotPWM : recenterPWM;
      drive(left ? 0 : rc,left ? rc : 0);
      return;
    }
    if (replacement && replay && relaunching && age<launchStraightMs) base=launchPWM;
    steer(base,correction);
  }
}
// Built-in LED. While stationary it always says what the next tap will do:
//   steady            route saved: tap = replay (actual run)
//   1 Hz, half on     trial selected: tap = dry run from START
//   4 Hz              checkpoint explicitly armed by c (one unsaved trial)
//   10 Hz flicker     fault, for faultBlinkMs, then the pattern above
// Holding the button: off until recalHoldMs (recalibrate, keep route), on until
// wipeHoldMs, then flicker (release = recalibrate and clear the route).
bool statusLight(uint32_t now) {
  if (moving()) return false;
  if (pressed && !ignoreRelease) {
    uint32_t held=now-downAt;
    return held>=wipeHoldMs ? now%100<50 : held>=recalHoldMs;
  }
  uint16_t phase=now%1000;
  if (state==LineSample) return phase<140;
  if (state==FloorSample) return phase<140 || (phase>=280 && phase<420);
  if (state==Fault && now-faultAt<faultBlinkMs) return now%100<50;
  if (replaySelected) return true;
  if (checkpointArmed) return now%250<125;
  return phase<500;
}
} // namespace

void setup() {
  const uint8_t outputs[]={4,5,6,7,8,9,10,red,status};
  for (uint8_t p:outputs) pinMode(p,OUTPUT);
  halt();
  pinMode(button,INPUT_PULLUP);
  Serial.begin(9600);
#if defined(__AVR__)
  paintStack();
#endif
#if defined(__AVR__) && defined(ADCSRA)
  if (fastAdcPrescaler) ADCSRA=(ADCSRA & ~0x07) | 0x05; // 500 kHz ADC clock
#endif
  if (replacement && EEPROM.read(runMarkerAddress)==runInProgress)
    Serial.println(F("Boot after interrupted run"));
  bench=Off;
  if (!record(wiringAddress,&wiring,sizeof(wiring),wiringTag,false) || wiring>7)
    wiring=defaultWiring;
  bool calibrated=record(calAddress,&cal,sizeof(cal),calTag,false) && goodContrast();
  routeValid=loadRoute();
  legCmValid=routeValid && route.length<CourseMap::capacity && EEPROM.read(pathAddress)==routeTag &&
             record(legAddress,legCm,sizeof(legCm),legTag,false);
  state=calibrated ? Idle : LineSample;
  pendingStartAt=0;
  checkpointArmed=checkpointRun=false;
  replaySelected=routeValid;
  activeMask=startLineCount=0;
  pressed=rawButton=ignoreRelease=false;
  pinMode(safeJumperPin,INPUT_PULLUP);
  pinMode(modeButton,INPUT_PULLUP);
  modeRaw=modeHeld=digitalRead(modeButton)==LOW;
  lastTick=millis();
  statusLit=false;
  digitalWrite(status,LOW);
  digitalWrite(red,LOW);
}
// Share one AVR print routine for the repeated comma + signed fields.
static void telemetryField(int value) __attribute__((noinline));
static void telemetryField(int value) {
  Serial.print(',');
  Serial.print(value);
}
void loop() {
  uint32_t now=millis();
  uint32_t elapsed=now-lastTick;
  if (elapsed<tickMs) return;
  lastTick=now;
  handleMode(now,bench!=Off || moving() || pendingStartAt || pressed || digitalRead(button)==LOW || state==LineSample || state==FloorSample);
  if (bench!=Off) { serviceBench(now); return; }
  bool wasMoving=moving();
  handleButton(now);
  // Discard commands sent during motion, a button press, or the start delay.
  const int cmd=Serial.available() ? Serial.read() : -1;
  // Start once the hand is clear. Only D2 can start motion.
  if (pendingStartAt) checkStart(now);
  else if (!wasMoving && !pressed && !rawButton) {
    if (cmd=='?') reportStatus();
    else if (cmd=='c' && !replaySelected && state!=LineSample && state!=FloorSample) {
      // Optional mid-maze practice is one-shot and never persists across boots.
      checkpointArmed=!checkpointArmed;
      reportStatus();
    }
    else if (cmd=='l') dumpRunLog();
    else if (cmd=='v') {
      // A stopped trial may have reused the route buffer. Read the actual
      // stored turn sequence before pairing it with the saved distances.
      if (replaySelected && routeValid && legCmValid && loadRoute()) reportPlan();
      else Serial.println(F("Select MAIN"));
    }
    else if (cmd=='m') startBench(now);
    else if (replacement && cmd=='j') startBench(now,true);
    else if (cmd=='t') {
      liveTelemetry=!liveTelemetry;
      lastTelemAt=now;
      Serial.println(liveTelemetry ? F("Telemetry ON") : F("Telemetry OFF"));
    }
    else if (cmd=='a' || cmd=='b' || cmd=='f') Serial.println(F("Lift wheels. m first"));
    else if (cmd=='p') {
      if (state==LineSample || state==FloorSample) Serial.println(F("All 8: white then black"));
      else reportLine(sense(true));  // diagnostic only, never starts the motors
    }
  }
  bool light=statusLight(now);
  if (light!=statusLit) { statusLit=light; digitalWrite(status,light); }
  if (wasMoving && moving()) {
    tick(now,elapsed);
    // At 9600 baud, skip a frame rather than blocking control on a busy TX buffer.
    if (liveTelemetry && moving() && now-lastTelemAt>=80 && Serial.availableForWrite()>=32) {
      lastTelemAt=now;
      // Live packet: @state,mask,err,cmdL,cmdR,cm[,replayStep]
      Serial.print('@'); Serial.print(uint8_t(state));
      telemetryField(activeMask);
      telemetryField(previousError);
      telemetryField(cmdLeft);
      telemetryField(cmdRight);
      Serial.print(',');
      // Redundant replay index survives missing start/junction messages.
      if (replay) {
        Serial.print(legCmNow());
        Serial.print(','); Serial.println(stepIndex);
      } else Serial.println(legCmNow());
    }
  }
}
