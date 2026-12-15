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
struct Calibration { int16_t black[8], white[8]; };
Calibration cal;
int16_t adcGain[8];
Route route;
uint8_t legCm[CourseMap::capacity];
CourseMap course;
enum State { Idle, LineSample, FloorSample, Follow, Probe, Pivot, Parking, AlignJunction, BackOff, Finished, Fault };
State state;
bool dryInterrupted = false;
bool replay, routeValid, legCmValid, pressed, rawButton, sawLeft, sawRight;
uint8_t leftVotes, rightVotes;
constexpr uint8_t sideFrames = 4;
bool mapActive, completeMap, traceValid, powered, haveError, statusLit, replaySelected;
bool modeRaw, modeHeld;
uint32_t modeChanged, lastCenterAt, narrowAt, probeClearAt;
uint16_t alignMs, recentProbeMs;
bool pendingCheckpoint, arcsOn, exploreMode, goalSaved;
uint32_t pendingStartAt, faultAt;
int runReplayPWM = replayPWM, runReplayStraightPWM = replayStraightPWM;
bool skipPivotExit, passedSideLine, passingStraight, inArc, pivotRightSpin;
uint8_t gapTicks;
constexpr uint8_t gapMinTicks = 20;                     // require ~40 ms white gap before Pivot accepts a line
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
bool liveTelemetry = false;
int16_t cmdLeft, cmdRight;
int previousError, lastA, lastB;
uint32_t softRevUntil, lastTelemAt;
Turn turning;
// Standard Meshmerize stores records through byte 621 (380 + 2 + 48*5).
// Use free Nano EEPROM for black-on-white. The physical motor wiring is shared.
constexpr int calAddress = 624, pathAddress = calAddress + sizeof(Calibration) + 3;
constexpr int dryFlagAddress = pathAddress + sizeof(Route) + 3, legAddress = dryFlagAddress + 1;
constexpr uint8_t routeTag = 0xD2, legacyRouteTag = 0xD1, legTag = 0xA1;
constexpr int wiringAddress=360;
constexpr uint8_t wiringTag=0xB4;
static_assert(calAddress >= 622 && wiringAddress+4 <= calAddress, "Black-on-white overlaps Meshmerize");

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
  if (EEPROM.read(pathAddress)!=legacyRouteTag)
    return record(pathAddress,&route,sizeof(route),routeTag,false) && route.length<=Route::capacity;
  // The first release used one byte per turn. Stream and validate its full
  // record so old boards can replay immediately, without a second RAM buffer.
  uint8_t length=EEPROM.read(pathAddress+1);
  if (length>Route::capacity) return false;
  uint16_t crc=crcByte(0xffff,length);
  for (uint8_t i=0;i<Route::capacity;++i) {
    uint8_t raw=EEPROM.read(pathAddress+2+i);
    crc=crcByte(crc,raw);
    if (i<length) {
      if (raw>Left) return false;
      route.set(i,Turn(raw));
    }
  }
  const int trailer=pathAddress+2+Route::capacity;
  if (EEPROM.read(trailer)!=uint8_t(crc) || EEPROM.read(trailer+1)!=uint8_t(crc>>8)) return false;
  route.length=length;
  return true;
}
void wheel(const Motor &m, int speed, bool brake) {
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
  } else softRevUntil=0;
  if (!powered || outA != lastA) wheel(motorA,outA,brake);
  if (!powered || outB != lastB) wheel(motorB,outB,brake);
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
// PD spikes must never turn line following into a pivot. Only deliberate
// manoeuvres (turns, recovery and practice back-off) may request reverse.
void steer(int base, int correction) {
  const int limit=min(base-minFollowPWM,(maxPWM-minFollowPWM)/2);
  correction=constrain(correction,-limit,limit);
  base=min(base,maxPWM-abs(correction));
  drive(base+correction,base-correction);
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
constexpr int faultAddress = legAddress + sizeof(legCm) + 3, runMarkerAddress = faultAddress + 1;
constexpr int logAddress = runMarkerAddress + 1;
constexpr uint8_t logTag=0xE1, logCapacity=48;
struct __attribute__((packed)) LogEntry { uint8_t kind, a, b; uint16_t val; };
static_assert(logAddress+2+logCapacity*sizeof(LogEntry)<=1024, "Black-on-white exceeds Nano EEPROM");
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
  EEPROM.update(logAddress, logTag);
}
void dumpRunLog() {
  if (EEPROM.read(logAddress) != logTag) {
    Serial.println(F("No saved run log"));
    return;
  }
  uint8_t count = EEPROM.read(logAddress + 1);
  if (count > logCapacity) count = logCapacity;
  Serial.print(F("Saved run log (")); Serial.print(count); Serial.println(F(" events):"));
  for (uint8_t i = 0; i < count; ++i) {
    LogEntry e;
    int addr = logAddress + 2 + int(i) * sizeof(LogEntry);
    uint8_t *p = reinterpret_cast<uint8_t*>(&e);
    for (unsigned k = 0; k < sizeof(LogEntry); ++k) p[k] = EEPROM.read(addr + k);
    if (e.kind == 'J') {
      Serial.print(F("J cm=")); Serial.print(e.a);
      Serial.print(F(" exits=")); Serial.print(e.b);
      Serial.print(F(" move=")); Serial.println(e.val);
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
  BackTimeout=8, TurnTimeout=9, EarlyGoal=10, LostStart=11, LostSide=12, NoSavedRoute=20
};
const __FlashStringHelper *stopMessage(uint8_t code) {
  switch (code) {
    case ButtonStop: return F("Stopped by button");
    case UnexpectedNode: return F("Unexpected junction");
    case MissingExit: return F("Stored exit missing");
    case MapLost: return F("Map lost after finish; saved route kept");
    case StorageFull: return F("No route storage");
    case BadStart: return F("Start blocked: centre black tape on A3/A4");
    case BackTimeout: return F("Back-off timeout");
    case TurnTimeout: return F("Turn timeout");
    case EarlyGoal: return F("Finish before end of route");
    case LostStart: return F("Start line lost: check height and calibration");
    case LostSide: return F("Line lost off side");
    case NoSavedRoute: return F("No valid saved route");
    default: return F("none");
  }
}
void fail(StopCode code) {
  halt();
  if (moving() && !replay) dryInterrupted=true;
  state=Fault;
  logEvent('F', code, state, legCmNow());
  saveRunLog();
  EEPROM.update(faultAddress,code);
  EEPROM.update(runMarkerAddress,0);
  faultAt=millis();
  Serial.println(stopMessage(code));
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
  Serial.println(F("ALT black tape / white tile"));
  Serial.println(replaySelected ? F("MAIN: saved route") : F("TRIAL: learn"));
  if (EEPROM.read(runMarkerAddress)==runInProgress)
    Serial.println(F("Previous run ended without a recorded stop; check reset or power interruption"));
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
    // Normalize black tape to 255 and white tile to 0, irrespective of sensor voltage direction.
    int span=cal.black[i]-cal.white[i];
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
  pendingStartAt=0;
  pendingCheckpoint=false;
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
  if (!replay) {
    route.length=0;
    course.reset();
    // Map even after a checkpoint restart: the frontier search cannot circle a
    // loop the way wall-following can. Only a continuous run from START is saved.
    mapActive=completeMap=true;
    traceValid=true;
    EEPROM.update(dryFlagAddress,0xDA);
  }
  Serial.println(replay ? F("Run: replay") : dryInterrupted ? F("Run: checkpoint explore, not saved")
                                                            : F("Run: dry from START"));
  if (safe) Serial.println(F("SAFE jumper: no arcs, slow replay"));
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
  // The four start readings have passed. Give both wheels the same first
  // command even if the line falls on only one of the centre sensors.
  drive(launchPWM,launchPWM);
}
void releaseButton(uint32_t now, uint32_t duration) {
  startLineCount=0;
  activeMask=0;
  if (duration>=recalHoldMs) {
    halt();
    pendingStartAt=0;
    pendingCheckpoint=false;
    digitalWrite(red,LOW);
    state=LineSample;
    if (duration>=wipeHoldMs) {
      // Clear on release even if power is removed before the next samples.
      EEPROM.update(pathAddress,0);
      EEPROM.update(legAddress,0);
      EEPROM.update(dryFlagAddress,0);
      EEPROM.update(calAddress,0);
      EEPROM.update(faultAddress,0);
      EEPROM.update(runMarkerAddress,0);
      replaySelected=routeValid=legCmValid=dryInterrupted=false;
      Serial.println(F("New maze: route cleared. Tap on black tape, then white tile"));
    } else {
      EEPROM.update(calAddress,0);
      Serial.println(F("Recalibrate, route kept: tap on black tape, then white tile"));
    }
  } else if (duration>=1000) {
    // An early release during a long hold must not launch the robot.
    pendingStartAt=0;
    Serial.println(F("Hold 3 s to recalibrate or 5 s to clear route"));
  } else if (state==LineSample) {
    capture(cal.black);
    state=FloorSample;
  } else if (state==FloorSample) {
    capture(cal.white);
    if (!goodContrast()) { state=LineSample; return; }
    record(calAddress,&cal,sizeof(cal),0xC1,true);
    Serial.println(F("Calibration saved"));
    state=Idle;
  } else if (state==Idle || state==Finished || state==Fault) {
    if (pendingStartAt && pendingCheckpoint) {
      // Second tap: the bot is at START, so this attempt can be saved.
      pendingCheckpoint=false;
      pendingStartAt=now;
    } else if (!pendingStartAt) {
      // A single tap after an interrupted dry run means a checkpoint restart,
      // but waits doubleTapMs for a possible second tap.
      pendingCheckpoint=!replaySelected && dryInterrupted;
      pendingStartAt=now;
    }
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
  replaySelected=!replaySelected;
  if (state==Fault || state==Finished) state=Idle;
  digitalWrite(red,LOW);
  Serial.println(replaySelected ? F("MAIN selected. D2 starts") : F("TRIAL selected. D2 starts"));
}
void startTurn(Turn move, bool left, bool right, uint32_t now, bool arc) {
  turning=move;
  state=Pivot;
  stateAt=now;
  gapTicks=0;
  centeredAt=0;
  inArc=arc && (move==Left || move==Right);
  // At a junction a return to the nearest frontier can require a U-turn.
  // Rotate through the empty side if possible. With two side exits, count
  // the intermediate line and leave it before accepting the return line.
  skipPivotExit=move==Back && left && right;
  passedSideLine=false;
  if (inArc) {
    drive(move==Right ? arcOuterPWM : arcInnerPWM, move==Right ? arcInnerPWM : arcOuterPWM);
  } else {
    // Use motor_check's right U-turn at a dead end. When a right branch
    // would interfere, pivot via the empty left side instead.
    bool pivotRight=move==Right || (move==Back && !right);
    pivotRightSpin=pivotRight;
    int speed=pivotRight ? pivotPWM : -pivotPWM;
    drive(speed,-speed);
  }
}
void notePivot(uint16_t ms) {
  // Keep the original compact live format. Saved logs also include the turn.
  logEvent('P', uint8_t(turning), 0, ms);
  Serial.print(F("P ms=")); Serial.println(ms);
}
void choose(bool left, bool straight, bool right, uint32_t now) {
  Turn move;
  if (replay) {
    if (stepIndex>=route.length) { fail(UnexpectedNode); return; }
    move=route.at(stepIndex++);
    if ((move==Left && !left) || (move==Right && !right) || (move==Straight && !straight)) {
      fail(MissingExit); return;
    }
  } else {
    uint8_t exits = (left << Left) | (straight << Straight) | (right << Right);
    const uint16_t cm = legCmNow();
    const uint16_t mapCm = cm == 0 ? 1 : cm;
    if (mapActive) mapActive=course.arrive(exits,mapCm);
    if (mapActive) {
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
      mapActive=course.arrive(exits,mapCm) && course.explore(move);
      logEvent('R', uint8_t(mapCm), exits, mapActive ? uint16_t(move) : 0xffff);
      Serial.println(F("Map resynchronised; retaining START trace"));
    }
    if (mapActive) course.depart(move);
    else if (goalSaved) { fail(MapLost); return; }
    else move=left ? Left : straight ? Straight : right ? Right : Back;
    if (traceValid && !goalSaved) traceValid=route.append(move);
    if (!traceValid && (!mapActive || !completeMap)) { fail(StorageFull); return; }
    logEvent('J', uint8_t(cm > 255 ? 255 : cm), exits, uint16_t(move));
    // Bench log for odometry calibration: leg length, exits seen, move taken.
    Serial.print(F("J cm=")); Serial.print(cm);
    Serial.print(F(" exits=")); Serial.print(exits);
    Serial.print(F(" move=")); Serial.println(uint8_t(move));
  }
  legDutyMs=0;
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
    routeValid=record(pathAddress,&route,sizeof(route),routeTag,true);
    legCmValid=routeValid && planned && record(legAddress,legCm,sizeof(legCm),legTag,true);
    if (routeValid) EEPROM.update(dryFlagAddress,0);
  }
  Serial.println(planned ? F("Mapped route") : allowTrace && traceValid ? F("Travelled route")
                                             : F("Route unchanged"));
  return planned;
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
  digitalWrite(red,HIGH);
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
  if (!replay && !dryInterrupted) {
    if (mapActive && !course.atGoal()) mapActive=course.arrive(0,uint16_t((boxLegDuty+dutyMsPerCm/2)/dutyMsPerCm),true);
    // After explore-after-finish the earlier saved route stands unless planning improves it.
    saveRoute(!goalSaved);
    replaySelected=routeValid;
    if (replaySelected) {
      Serial.print(F("MAIN: saved route, decisions="));
      Serial.println(route.length);
    }
  }
  EEPROM.update(runMarkerAddress,0);
  saveRunLog();
  state=Finished;
  Serial.print(replay ? F("Replay ms: ") : F("Dry attempt ms: "));
  Serial.println(now-startedAt);
  if (liveTelemetry && !dryInterrupted) reportPlan();
  if (!replay && !dryInterrupted)
    Serial.println(now-startedAt<=dryPracticeTargetMs ? F("Within practice target") : F("Over practice target"));
#if defined(__AVR__)
  Serial.print(F("Untouched RAM bytes: "));
  Serial.println(untouchedRam());
#endif
}
struct Reading { uint8_t mask; int error; }; // -112 left, +112 right
int pdCorrection(int error, int delta, uint32_t elapsed) {
  const int kp = replay ? replayProportionalPWM : proportionalPWM;
  const int kd = replay ? replayDerivativePWMms : derivativePWMms;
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
    int32_t scaled=int32_t(analogRead(inputPins[p])-cal.white[p])*adcGain[p];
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
  return (mask & 0x18) && !(mask & 0xc3);
}
void reportLine(Reading r) {
  Serial.print(F("Line L->R "));
  for (uint8_t i=0;i<8;++i) Serial.print((r.mask & (1U<<i)) ? '1' : '0');
  Serial.print(F(" error ")); Serial.print(r.error);
  Serial.println(startLine(r.mask) ? F(" READY") : F(" CHECK alignment/order"));
}

// Stationary Serial Monitor setup. Each pulse needs its own command. A and B
// use the raw motor_check pins, while f uses the proposed correction. A reset,
// timeout, button press or x discards an unconfirmed change.
enum Bench : uint8_t { Off, WaitA, PulseA, ObserveA, WaitB, PulseB, ObserveB,
                      WaitForward, PulseForward, Confirm };
Bench bench=Off;
uint8_t candidate;
uint32_t benchAt;
constexpr uint16_t pulseMs=900;
void startBench(uint32_t now) {
  halt();
  bench=WaitA;
  benchAt=now;
  candidate=0;
  Serial.println(F("Lift wheels clear. x or D2 cancels. Send a to test A for 0.9 s."));
}
void serviceBench(uint32_t now) {
  const bool down=digitalRead(button)==LOW;
  const int cmd=Serial.available() ? Serial.read() : -1;
  if (down || cmd=='x' || now-benchAt>=60000UL) {
    halt();
    bench=Off;
    if (down) {
      // Consume this entire press, including its release, so it cannot start a run.
      rawButton=pressed=ignoreRelease=true;
      changed=downAt=now;
    }
    Serial.println(F("Motor setup cancelled. Settings unchanged."));
    return;
  }
  const bool pulsing = bench==PulseA || bench==PulseB || bench==PulseForward;
  if (pulsing) {
    if (now-benchAt<pulseMs) return;
    halt();
    benchAt=now;
    if (bench==PulseForward) {
      bench=Confirm;
      Serial.println(F("Both tyre tops moved toward the sensors? y saves, f repeats, x cancels."));
    } else {
      bench=bench==PulseA ? ObserveA : ObserveB;
      Serial.println(F("Looking from behind, forward = tyre TOP toward sensors."));
      Serial.println(F("1 left forward, 2 left backward, 3 right forward, 4 right backward. Or send b/f, x cancels."));
    }
    return;
  }
  if (cmd=='a') {
    drive(launchPWM,0,0,false);
    bench=PulseA;
  } else if (cmd=='b') {
    drive(0,launchPWM,0,false);
    bench=PulseB;
  } else if (cmd>='1' && cmd<='4' && (bench==ObserveA || bench==ObserveB)) {
    const bool onRight=cmd>='3', backward=cmd=='2' || cmd=='4';
    if (bench==ObserveA) {
      candidate=(onRight ? swapAB : 0) | (backward ? flipA : 0);
      bench=WaitB;
      Serial.println(F("Send b to test B for 0.9 s."));
    } else if (onRight==bool(candidate & swapAB)) {
      Serial.println(F("Same wheel twice. Repeat b or send x and check connections."));
    } else {
      if (backward) candidate|=flipB;
      bench=WaitForward;
      Serial.println(F("Send f to check both wheels forward for 0.9 s."));
    }
  } else if (cmd=='f') {
    const uint8_t testMap=(bench==WaitForward || bench==Confirm) ? candidate : wiring;
    drive(launchPWM,launchPWM,testMap);
    bench=PulseForward;
  } else if (cmd=='y' && bench==Confirm) {
    // Intentionally separate from calibration, route, and interrupted-run data.
    record(wiringAddress,&candidate,sizeof(candidate),wiringTag,true);
    uint8_t saved;
    if (record(wiringAddress,&saved,sizeof(saved),wiringTag,false) && saved==candidate) {
      wiring=saved;
      Serial.println(F("Motor setup saved. Normal button control restored."));
    } else Serial.println(F("Motor setup save failed. Check before running."));
    bench=Off;
  } else return;
  benchAt=now;
}

void checkStart(uint32_t now) {
  if (rawButton) { startLineCount=0; return; }
  const uint32_t delayMs=pendingCheckpoint ? doubleTapMs : startDelayMs;
  const uint32_t age=now-pendingStartAt;
  // Sample during the existing hand-clear delay. Reserve time for slower loops.
  if (age+40 < delayMs) return;
  Reading r=sense(true);
  if (!startLine(r.mask)) startLineCount=0;
  else if (startLineCount<startLineSamples) ++startLineCount;
  if (age<delayMs) return;
  if (startLineCount<startLineSamples) {
    pendingStartAt=0;
    pendingCheckpoint=false;
    fail(BadStart);
    reportLine(r);
    return;
  }
  // Commit a double-tap restart only after the sensor check passes.
  if (!pendingCheckpoint && !replaySelected) dryInterrupted=false;
  startRun(now);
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
    // cannot leave the robot driving indefinitely inside the black box.
    if (state==Parking || (state==Probe && broadAt)) {
      boxTravelDuty += min(elapsed,uint32_t(1000))*uint32_t(effectiveDuty);
    }
    const int32_t limit=256L*dutyMsPerCm;
    if (elapsed>uint32_t(limit/maxPWM)) legDutyMs=limit;
    else { legDutyMs+=int32_t(elapsed)*effectiveDuty; if (legDutyMs>limit) legDutyMs=limit; }
  }
  Reading r=sense();
  bool center=r.mask & 0x18;
  bool left=(r.mask & 0x03)==0x03, right=(r.mask & 0xc0)==0xc0;
  const bool broad = r.mask==0xff;
  uint32_t age=now-stateAt;
  if (state==AlignJunction) {
    // Back out only the estimated overshoot using pivotPWM so loaded N20s overcome static friction.
    backTarget-=int32_t(elapsed)*(pivotPWM-motorDeadbandPWM);
    if (backTarget<=0) choose(sawLeft,throughJunction,sawRight,now);
    else if (age>=turnTimeoutMs) fail(BackTimeout);
    else drive(-pivotPWM,-pivotPWM);
    return;
  }
  if (state==Parking) {
    // Carry the last clean strip-speed estimate into the shallow practice
    // goal. No new trailing edge is available while driving over the box.
    const uint32_t target=shortPracticeBox ? finishDuty*recentProbeMs/probeMs : finishDuty;
    if (broad) {
      blankAt=0;
      if (boxTravelDuty>=target) finish(now);
      return;
    }
    if (!blankAt) blankAt=now;
    if (now-blankAt<settleMs) return;
    // On a short box a fast approach can reach the far tile edge before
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
  if (state==Pivot) {
    if (!center) {
      if (gapTicks < 255) ++gapTicks;
    } else if (gapTicks < gapMinTicks) {
      gapTicks = 0;
    }
    // The next line after a missed quarter can be the incoming corridor.
    // Never report a full reversal as a successful quarter-turn.
    if (age>(turning==Back ? backMaxMs : quarterMaxMs)) { fail(TurnTimeout); return; }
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
      int speed=pivotRightSpin ? pivotPWM : -pivotPWM;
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
    const bool lineHit = (r.mask & 0x18)==0x18 && !(left && right);
    if (gapTicks>=gapMinTicks && age>=(turning==Back ? backMinMs : quarterMinMs) && lineHit) {
      if (!centeredAt) centeredAt=now;
      if (now-centeredAt>=settleMs) {
        if (!replay) notePivot(uint16_t(age));
        legDutyMs=0;
        follow(now);
        int sp = replay ? runReplayPWM : probePWM;
        drive(sp,sp);
      }
    } else centeredAt=0;
    return;
  }
  // A V or a skewed T can show two separated black groups with a white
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
  bool allowJunction = age>=postTurnBlankMs;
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
  if (state==Follow && allowJunction && (split || now-lastCenterAt<=cornerWindowMs) && (leftSeen || rightSeen)) {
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
  }
  lastMask=r.mask;
  if (state==Probe) {
    centerHistory=((centerHistory<<1) | center) & 7;
    // Count independent sightings during this crossing. Keep both genuine
    // branches on a skewed cross even if one stays visible much longer.
    if (leftSeen && leftVotes < sideFrames) ++leftVotes;
    if (rightSeen && rightVotes < sideFrames) ++rightVotes;
    sawLeft = leftVotes == sideFrames;
    sawRight = rightVotes == sideFrames;
    const bool arcNext = replay && arcsOn && !passingStraight && stepIndex<route.length &&
                         (route.at(stepIndex)==Left || route.at(stepIndex)==Right);
    if (broad && broadAt && now-broadAt>=verifyAfterMs) {
      const uint32_t phase=now-broadAt-verifyAfterMs;
      const int bend=phase>=4*sweepMs ? 0 : (phase<sweepMs || phase>=3*sweepMs) ? sweepPWM : -sweepPWM;
      drive(probePWM+bend,probePWM-bend);
    } else if (broad) {
      drive(probePWM,probePWM);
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
      steer(probePWM, correction);
    } else {
      haveError = false;
      previousError = 0;
      drive(probePWM,probePWM);
    }
    if (broad) {
      // The box node sits where the axle was when the box was first seen.
      narrowAt=0;
      if (!broadAt) { broadAt=now; boxLegDuty=legDutyMs; boxTravelDuty=0; }
      if (boxTravelDuty>=confirmDuty) {
        if (!replay && exploreMode && completeMap && mapActive && !course.atGoal())
          mapActive=course.arrive(0,uint16_t(boxLegDuty<=0 ? 0 : (boxLegDuty+dutyMsPerCm/2)/dutyMsPerCm),true);
        uint32_t used=now-startedAt;
        if (!replay && exploreMode && !dryInterrupted && !goalSaved && mapActive && course.atGoal() &&
            used+used/2 < dryBudgetMs && course.worthExploring()) {
          // Save the route found so far, then look for a shorter one if time allows.
          // Stop first: EEPROM writes block for up to ~0.35 s.
          halt();
          saveRoute(true);
          goalSaved=routeValid;
          if (goalSaved) {
            digitalWrite(red,HIGH);
            state=BackOff;
            backTarget=legDutyMs-boxLegDuty;
            stateAt=lastTick=millis();  // exclude the stationary EEPROM write from reverse travel
            drive(-probePWM,-probePWM);
            return;
          }
        }
        state=Parking;
        stateAt=lastTick=millis();
        blankAt=0;
        drive(parkPWM,parkPWM);
        return;
      }
    } else {
      // After a prolonged black crossing, let the outgoing readings replace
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
      // Reject clipped pulses and wide patches as speed references.
      const uint32_t span=probeClearAt-stateAt;
      const uint32_t estimate=span*(sensorLeadMm+lineWidthMm/2)/lineWidthMm;
      if (estimate>=probeMs*3UL/4 && estimate<=probeMs*5UL/4) {
        alignMs=uint16_t(estimate);
        recentProbeMs=(recentProbeMs+alignMs)/2;
      } else alignMs=probeMs;
    }
    if (age>=(alignMs ? alignMs : probeMs) && !broad && (clear || age>=probeMs+200)) {
      // One noisy centre sample at axle alignment must not change the map.
      bool straight=centerHistory==3 || centerHistory==5 || centerHistory>=6;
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
  if (!r.mask) {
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
        logEvent('L', previousError>=0 ? 1 : 0, uint8_t(min(abs(previousError), 255)), legCmNow());
      }
      // A line which slid off the outer edge is weak evidence for a dead end:
      // arc toward the last sighting, then pivot that way, then give up.
      if (blank<lineRecoveryMs) {
        int steer=previousError>0 ? probePWM/2 : -probePWM/2;
        drive(probePWM+steer,probePWM-steer);
      } else if (blank<lineRecoveryMs+lineSearchMs) {
        int sp=previousError>0 ? pivotPWM : -pivotPWM;
        drive(sp,-sp);
      } else if (blank<lineRecoveryMs+lineSearchMs+350) {
        // One bounded sweep back in case the first search overshot the tape.
        const int sp=previousError>0 ? -probePWM : probePWM;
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
  const int baseMin=launching ? launchPWM : (replay ? runReplayPWM : learnPWM);
  const int baseMax=replay ? runReplayStraightPWM : learnStraightPWM;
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
  }
  if (replay && useLookAhead && legCmValid && stepIndex<CourseMap::capacity && stepIndex<route.length &&
      route.at(stepIndex)!=Straight && legCm[stepIndex]>0) {
    int32_t travelledCm=legDutyMs/int32_t(dutyMsPerCm);
    if (travelledCm+lookAheadBrakingCm>=legCm[stepIndex] && base>runReplayPWM)
      base=runReplayPWM;
  }
  int correction=pdCorrection(r.error, delta, elapsed);
  haveError=true;
  previousError=r.error;
  if (now-startedAt<launchStraightMs && startLine(r.mask)) drive(launchPWM,launchPWM);
  else steer(base,correction);
}
// Built-in LED. While stationary it always says what the next tap will do:
//   steady            route saved: tap = replay (actual run)
//   1 Hz, half on     trial selected: tap = dry run from START
//   4 Hz              dry run was interrupted: tap = checkpoint explore (not saved),
//                     double tap = fresh dry run from START (saved)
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
  if (dryInterrupted) return now%250<125;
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
  bench=Off;
  if (!record(wiringAddress,&wiring,sizeof(wiring),wiringTag,false) || wiring>7)
    wiring=defaultWiring;
  bool calibrated=record(calAddress,&cal,sizeof(cal),0xC1,false) && goodContrast();
  routeValid=loadRoute();
  legCmValid=routeValid && route.length<CourseMap::capacity && EEPROM.read(pathAddress)==routeTag &&
             record(legAddress,legCm,sizeof(legCm),legTag,false);
  dryInterrupted=!routeValid && EEPROM.read(dryFlagAddress)==0xDA;
  state=calibrated ? Idle : LineSample;
  pendingStartAt=0;
  pendingCheckpoint=false;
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
  // Start once the hand is clear; a checkpoint tap waits out the double-tap window.
  if (pendingStartAt) checkStart(now);
  else if (!wasMoving && !pressed && !rawButton) {
    if (cmd=='?') reportStatus();
    else if (cmd=='l') dumpRunLog();
    else if (cmd=='v') {
      if (replaySelected && routeValid && legCmValid && loadRoute() &&
          record(legAddress,legCm,sizeof(legCm),legTag,false))
        reportPlan();
      else Serial.println(F("Select saved MAIN first"));
    }
    else if (cmd=='m') startBench(now);
    else if (cmd=='t') {
      liveTelemetry=!liveTelemetry;
      lastTelemAt=now;
      Serial.println(liveTelemetry ? F("Telemetry ON") : F("Telemetry OFF"));
    }
    else if (cmd=='a' || cmd=='b' || cmd=='f') Serial.println(F("Send m first (wheels lifted) before a/b/f."));
    else if (cmd=='p') {
      if (state==LineSample || state==FloorSample) Serial.println(F("Calibrate all 8 on black tape, then white tile"));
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
      // Live packet for Launch_Maze_Visualizer_Alt: @state,mask,err,cmdL,cmdR,cm[,replayStep]
      Serial.print('@'); Serial.print(uint8_t(state));
      Serial.print(','); Serial.print(activeMask);
      Serial.print(','); Serial.print(previousError);
      Serial.print(','); Serial.print(cmdLeft);
      Serial.print(','); Serial.print(cmdRight);
      Serial.print(',');
      // Redundant replay index survives missing start/junction messages.
      if (replay) {
        Serial.print(legCmNow());
        Serial.print(','); Serial.println(stepIndex);
      } else Serial.println(legCmNow());
    }
  }
}
