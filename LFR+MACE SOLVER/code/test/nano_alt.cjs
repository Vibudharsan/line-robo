// Drive the compiled Nano via A7..A0 (physical left to right), D2 and D11.
const assert=require('node:assert/strict');
const path=require('node:path');
const {loadHex,boot,EEPROMMemoryBackend}=require('./nano_board.cjs');
const program=loadHex(process.argv[2] || path.resolve(__dirname,'../build/verified-alt/Meshmerize_Alt.ino.hex'));
const nv=new EEPROMMemoryBackend(1024);
let h;
function reset() { h=boot(program,nv); h.advance(80); assert(!h.enabled()); }
function surface(mask,ms=0) {
  for(let i=0;i<8;i++) h.adc.channelValues[7-i]=((mask>>i)&1?900:100)*5/1024;
  h.advance(ms);
}
function button(ms=70,wait=90){h.d.setPin(2,false);h.advance(ms);h.d.setPin(2,true);h.advance(wait);}
function mode(){h.b.setPin(3,false);h.advance(65);h.b.setPin(3,true);h.advance(65);}
function ask(){assert(h.serial.writeByte(63));h.advance(200);return h.log.split('Last recorded fault: ').at(-1).trim();}
function calib(){surface(255);button();surface(0);button(65,270);assert.equal(nv.memory[624],calTag);}
function launch(){surface(0x18);button(65,550);assert(h.enabled());}
function fresh(){nv.memory.fill(255);reset();calib();launch();}
function pivot(){return h.enabled() && !!(h.data[0x25]&5);}
function diff(){return h.data[0x48]-h.data[0x47];}
// For a custom 300 RPM build pass 300 after the HEX path.
const rpm=Number(process.argv[3] || 1000);
assert([300,1000].includes(rpm));
const updated=rpm===1000;
const oldTape=process.argv.includes('--old150');
const calTag=oldTape?0xc1:0xc2, routeTag=oldTape?0xd2:0xd3, legTag=oldTape?0xa2:0xa3;
// Pass --old150 after 1000 to run the earlier time-series fixtures
// against the pre-load-test HEX. The new profile crosses a strip in 101 ms.
const loaded=updated && !process.argv.includes('--old150');
const trial=loaded?145:updated?144:150;
const header=updated?' [ALT-1000]':'';
function expectPWM(command) {
  const duty=command;
  assert(h.enabled());
  assert.deepEqual([h.data[0x48],h.data[0x47]],[duty,duty]);
}
// Keep a sentinel in the original Test 4 region. Check both sensor voltage
// directions and a low-contrast surface through the actual serial commands.
function send(cmd) {
  assert(h.serial.writeByte(cmd.charCodeAt(0)));
  h.advance(110);
}
// Read the actual output pins, including constant zero / full duty.
function pins() {
  if(!h.enabled()) return [0,0];
  const d=h.data,pb=d[0x25],pd=d[0x2b],timer=d[0x44];
  const a=(timer&32)?d[0x48]:(pd&32)?255:0;
  const b=(timer&128)?d[0x47]:(pd&64)?255:0;
  return [a*((pd>>7)-(pb&1)),b*(((pb>>1)&1)-((pb>>2)&1))];
}
reset();
const untouched=nv.memory.slice();
send('f');assert(!h.enabled());
send('m');
const bench=loaded?185:120;
for(const [cmd,pair] of [['a',[bench,0]],['b',[0,bench]],['f',[bench,bench]]]) {
  send(cmd);assert.deepEqual(pins(),pair);
  h.advance(loaded?30:770);assert(h.enabled());h.advance(loaded?20:40);assert(!h.enabled());
  h.advance(180); // let the 9600-baud prompt drain before the next command
}
send('x');
assert.deepEqual(nv.memory,untouched);
console.log('PASS: lifted-wheel m a/b/f duty and direction, timeout and no write');
if(loaded) {
  for(const cmd of ['f','u']) {
    send('j');send(cmd);assert(!h.enabled()); // debounce
    h.advance(250);assert(h.serial.writeByte(cmd.charCodeAt(0)));
    h.advance(25);assert.deepEqual(pins(),cmd==='u'?[-230,0]:[245,245]);
    h.advance(40);assert.deepEqual(pins(),cmd==='u'?[-235,235]:[245,245]);
    h.advance(80);assert.deepEqual(pins(),cmd==='u'?[-220,220]:[185,185]);
    h.advance(146);assert.deepEqual(pins(),cmd==='u'?[-195,195]:[185,185]);
    h.advance(16);assert(!h.enabled());send(cmd);assert(!h.enabled());
    for(const cancel of ['x','D2']) {
      send('j');h.advance(300);send(cmd);assert(h.enabled());
      if(cancel==='x') send('x'); else button(65,350);
      assert(!h.enabled());
    }
  }
  send('j');h.advance(10010);send('f');assert(!h.enabled());
  assert.deepEqual(nv.memory,untouched);assert(!h.log.includes('Run:'));
  // Test 1's partial wheel survey must never flip a later forward pulse.
  send('m');send('a');h.advance(1040);send('4');send('b');h.advance(1040);
  for(let i=0;i<2;i++){send('f');assert.deepEqual(pins(),[185,185]);h.advance(980);}
  send('x');assert.deepEqual(nv.memory,untouched);
  console.log('PASS: floor pulses, single shot, cancel, expiry, incomplete survey');
} else if(rpm===1000) {
  send('j');assert(!h.enabled());send('f');assert(!h.enabled()); // too early
  h.advance(220);send('f');assert.deepEqual(pins(),[150,150]);
  h.advance(132);assert(h.enabled());h.advance(16);assert(!h.enabled());
  send('f');assert(!h.enabled()); // one-shot
  for(const cancel of ['x','D2']) {
    send('j');h.advance(310);send('f');assert.deepEqual(pins(),[150,150]);
    if(cancel==='x') send('x'); else button(65,350);
    assert(!h.enabled());
  }
  send('j');h.advance(10010);send('f');assert(!h.enabled());
  assert.deepEqual(nv.memory,untouched);
  assert(!h.log.includes('Run:'));
  console.log('PASS: j then f, PWM 150, 250 ms cutoff, x/D2, expiry, no replay or EEPROM write');
}
nv.memory.fill(255);reset();calib();surface(0x18);button(65,0);
for(let i=0;i<400 && !h.enabled();i++) h.advance(1);
assert.deepEqual(pins(),loaded ? [245,245] : rpm===1000 ? [150,150] : [120,120]);
button();assert(!h.enabled());
console.log('PASS: D2 launch uses the expected physical PWM');
nv.memory.fill(255);
nv.memory.fill(0xa5,0,624);
const original=nv.memory.slice(0,624);
reset();
surface(0); button();button(65,240);
assert.match(h.log,/Calibration rejected/);
assert(!h.enabled());
for(const highWhite of [true,false]) {
  const show=bits=>surface(highWhite ? bits : 255^bits);
  show(255);button();show(0);button(65,270);
  assert.equal(nv.memory[624],calTag);
  reset();send('?');assert.match(h.log,oldTape ? /ALT black tape/ : /ALT white line/);
  for(const mask of [0,1,0x18,0x80,255]) {
    show(mask);send('p');
    const bits=mask.toString(2).padStart(8,'0').split('').reverse().join('');
    assert(h.log.trim().split('\n').at(-1).startsWith('Line L->R '+bits+' error'));
    assert(!h.enabled());
  }
  show(0x18);button(65,550);assert(h.enabled());
  show(255);h.advance(2750);assert(h.red() && !h.enabled());
  assert.equal(nv.memory[659],routeTag);
  if (!oldTape) {
    // Simulate valid records from the black-line build. Its CRC covers
    // the payload only. Neither old record may arm the white-line bot.
    nv.memory[624]=0xc1; nv.memory[659]=0xd2;
    nv.memory[712]=updated?0xa2:0xa1;
    reset(); send('p'); assert.match(h.log,/All 8: white then black/);
    send('?'); assert.match(h.log,/TRIAL: learn from START/);
    show(255);button();show(0);button(65,270);
    assert(!h.enabled());assert.equal(nv.memory[624],calTag);
    reset(); send('?');assert.match(h.log,/TRIAL: learn from START/);
    show(24);send('p');assert.match(h.log,/00011000 error 0 READY/);
  }
  button(5050,200);
  assert.deepEqual(nv.memory.slice(0,624),original);
}
console.log('PASS: line and floor calibration, both ADC polarities, low contrast, p, storage isolation');

// Read both PWM registers after the straight ramp. D3 is sampled on each start.
fresh();surface(0x18,220);expectPWM(loaded?145:updated?150:195);
surface(0x04,20);
// Steering must not increase mean forward speed, even on a hard correction.
if(loaded) {const [l,r]=pins();assert(l>=105 && l<r && r<=185 && (l+r)/2<=145);}
else assert((h.data[0x48]+h.data[0x47])/2<=trial+0.5);
nv.memory.fill(255);reset();h.d.setPin(3,false);calib();launch();
surface(0x18,220);expectPWM(loaded?145:updated?128:trial);
if(updated) surface(0x18,1900); // enough distance to accelerate before goal braking
surface(255,2750);assert(h.red() && !h.enabled());
launch();surface(0x18,220);expectPWM(loaded?165:updated?132:190);
surface(255,2750);assert(h.red() && !h.enabled());
h.d.setPin(3,true);launch();surface(0x18,220);expectPWM(loaded?245:updated?183:250);
if(updated) {
  button(); // stop replay, then exercise the preflight without resetting RAM
  assert.equal(nv.memory[712],legTag);
  nv.memory[712]=0xa1; // distances from the previous profile
  launch();surface(0x18,220);expectPWM(loaded?185:132);button();
  nv.memory[712]=legTag;nv.memory[713]^=1; // CRC error
  reset();launch();surface(0x18,220);expectPWM(loaded?185:132);button();
  console.log('PASS: old or corrupt braking data keeps replay at approach speed');
}
console.log('PASS: trial cruise drops on drift, SAFE trial/replay and normal replay speeds');

// A button stop used to turn every later single tap into an unsaved checkpoint.
// Seed the stale marker left by older firmware and retry from START as well.
fresh(); button(); assert(!h.enabled());
launch(); assert(h.log.trim().endsWith('Run: dry from START'+header));
nv.memory[711]=0xda;
reset(); launch(); assert.match(h.log,/Run: dry from START/);
surface(0xf8,35);surface(0x18,910);surface(0x18,600);
surface(255,2750);
assert(h.red() && !h.enabled());
assert.match(h.log,/MAIN: saved route, decisions=1/);
assert.equal(nv.memory[659],routeTag);
assert.equal(nv.memory[661]&3,0); // Straight, even when left is now available.
const learned=nv.memory.slice(659,711);
for(const reboot of [false,true]) {
  if(reboot) reset();
  ask();assert.match(h.log,/MAIN: saved route\r?\nLast recorded fault/);
  launch();assert(h.log.trim().endsWith('Run: replay'+header));
  surface(255,loaded?170:280);surface(0x18,150);
  assert(h.enabled() && !pivot());
  surface(0x18,600);surface(255,2750);
  assert(h.red() && !h.enabled());assert.match(h.log,/Replay ms/);
  assert.deepEqual(nv.memory.slice(659,711),learned);
}
console.log('PASS: stop, single-tap START retry, stale flag, verified save, same-session and cold-boot replay');

// Checkpoint exploration requires an explicit command and cannot overwrite a route.
mode();send('c');launch();assert.match(h.log,/Run: checkpoint explore, not saved/);
surface(0x18,220);expectPWM(loaded?145:updated?128:trial);
surface(255,2750);assert(h.red() && !h.enabled());
assert.deepEqual(nv.memory.slice(659,711),learned);
launch();assert(h.log.trim().endsWith('Run: dry from START'+header));
surface(255,2750);assert.match(h.log,/MAIN: saved route, decisions=0/);
// The replay preflight rejects a damaged route before enabling either motor.
nv.memory[661]^=1;
surface(0x18);button(65,600);assert(!h.enabled());
assert.match(h.log,/No valid saved route/);
console.log('PASS: one-shot checkpoint, straight route save and bad-CRC start rejection');
if(loaded) {
  // Final Test 2. Directly inspect the TB6612 brake pins at the first
  // side reading, then verify the slower axle advance and second brake.
  for(const arm of [31,252,255]) {
    fresh();surface(arm,16);assert(h.enabled());assert.deepEqual(pins(),[0,0]);
    assert.equal(h.data[0x2b]&0xe0,0xe0);assert.equal(h.data[0x25]&7,7);
    surface(arm,84);expectPWM(arm===255?155:145);
    surface(0,70);expectPWM(145);
    surface(0,95);assert.deepEqual(pins(),[0,0]);assert(!h.log.includes('J cm='));
    surface(0,125);assert.deepEqual(pins(),[0,0]);assert.match(h.log,/J cm=/);
  }
  fresh();surface(248,1200);assert.equal(h.log.match(/J cm=/g)?.length,1);
  // The real final turn showed 128 then 224 at 556 ms. Continue only
  // while the expected side is arriving. A stuck flank must still stop.
  for(const lock of [true,false]) {
    fresh();surface(252,100);surface(0,825);surface(128,53);surface(224,48);
    assert(h.enabled() && pivot());
    if(lock) {
      surface(112,18);surface(24,165);
      assert(h.enabled() && pins().every(v=>v>0));assert.match(h.log,/P ms=60[0-9]|P ms=61[0-9]/);
    } else {
      surface(224,200);assert(!h.enabled());assert.match(h.log,/Turn timeout move=1 ms=62[1-5] mask=224/);
    }
  }
  console.log('PASS: Final Test 2 two-stage braking, held arm, late right lock and stuck tip');
  // Final Test 1. A lingering edge used to drive forward for 473 ms.
  // Sample straight only after braking, and honour D2 during the hold.
  for (const interrupt of [false,true]) {
    fresh();surface(248,270);
    assert.deepEqual(pins(),[0,0]);assert(!h.log.includes('J cm='));
    if (interrupt) {
      button(60,80);assert(!h.enabled());assert.match(h.log,/Stopped by button/);
      assert(!h.log.includes('J cm='));
    } else {
      surface(0,135);assert.match(h.log,/exits=2 move=1/);
      assert.deepEqual(pins(),[0,0]);
    }
  }
  // The outside pair remains lit at release, then the same stripe slides
  // outward. A fresh wide branch must still be taken on either side.
  for (const mirror of [false,true]) {
    fresh();surface(255,100);surface(0,560);
    surface(mirror?248:31,255);
    surface(mirror?120:30,75);surface(mirror?240:15,85);surface(60,250);
    assert.equal(h.log.match(/J cm=/g)?.length,1);
    assert(h.enabled() && pins().every(v=>v>0));
    surface(mirror?31:248,100);surface(0,320);
    assert.deepEqual(h.log.match(/exits=\d+ move=\d/g),
      ['exits=10 move=3',mirror?'exits=8 move=3':'exits=2 move=1']);
  }
  console.log('PASS: Final Test 1 brake before decision, D2, post-turn drift and fresh branches');
  // Test 12. A 120 ms bar previously stretched the approach to over
  // 300 ms. Verify the brake, inner-tip slowdown and short exit pulse
  // on both the two-arm T and a right-only corner.
  for (const sign of [-1,1]) {
    fresh();
    surface(sign<0?255:248,120);
    surface(0,145); assert.deepEqual(pins(),[0,0]);
    surface(0,115); assert.deepEqual(pins(),[0,0]);
    surface(0,87); assert.deepEqual(pins(),[220*sign,-220*sign]);
    surface(0,160); surface(sign<0?7:224,15);
    assert.deepEqual(pins(),[135*sign,-135*sign]);
    surface(24,70); assert.deepEqual(pins(),[0,0]);
    surface(24,55); expectPWM(190);
    surface(24,45); assert(pins().every(v=>v>0 && v<=175));
    surface(24,300);
    assert.deepEqual(h.log.match(/exits=\d+ move=\d/g),[sign<0?'exits=10 move=3':'exits=2 move=1']);
    assert.equal(nv.memory[659],255);
  }
  console.log('PASS: Test 12 wide crossing, both turn directions and reduced exit pulse');
  // Brake before and after both trial turns. The pauses must not count
  // toward the lock window or be mistaken for ongoing rotation.
  for(const dir of [-1,1]) {
    fresh();surface(24,630);surface(dir<0?255:248,100);surface(0,200);
    assert(h.enabled());assert.deepEqual(pins(),[0,0]);
    surface(0,55);assert.deepEqual(pins(),[0,0]);
    surface(0,105);
    assert.deepEqual(pins(),[220*dir,-220*dir]);
    surface(0,160);assert.deepEqual(pins(),[195*dir,-195*dir]);
    surface(dir<0?7:224,50);surface(24,6);assert.deepEqual(pins(),[0,0]);
    surface(24,70);assert.deepEqual(pins(),[0,0]);surface(24,48);expectPWM(190);surface(24,770);expectPWM(145);
    surface(0,300);assert.deepEqual(pins(),[0,0]);surface(0,72);assert.deepEqual(pins(),dir<0?[-230,0]:[0,-230]);
    surface(0,60);assert.deepEqual(pins(),[235*dir,-235*dir]);
    surface(0,110);assert.deepEqual(pins(),[195*dir,-195*dir]);
    surface(0,280);assert.deepEqual(pins(),[160*dir,-160*dir]);
    surface(dir<0?1:128,80);assert.deepEqual(pins(),[135*dir,-135*dir]);
    surface(0,240);assert.deepEqual(pins(),[195*dir,-195*dir]);
    surface(0,690);assert(!h.enabled() && !h.red());
    assert.match(h.log,/Turn timeout move=2 ms=140[1-5] mask=0 spin=[LR] seen=1/);assert.equal(nv.memory[659],255);
  }
  // Final Test 1 dead end. First sighting was a single outer tip near
  // 500 ms. The bot must keep sweeping gently until the centre pair,
  // brake, then steer the offset returning stripe without logging a node.
  fresh();surface(24,630);surface(0,820);
  assert.equal(Math.abs(pins()[0]),160);
  surface(1,45);assert.equal(Math.abs(pins()[0]),135);
  surface(7,35);surface(30,42);assert.deepEqual(pins(),[0,0]);
  surface(240,160);surface(248,80);surface(60,420);
  assert.match(h.log,/P ms=5[5-9]\d/);
  assert.deepEqual(h.log.match(/exits=\d+ move=\d/g),['exits=0 move=2']);
  assert(h.enabled() && pins().every(v=>v>0));button();
  console.log('PASS: Final Test 1 U-turn taper, centre lock and offset return');
  // Latest physical run timed out at 1201 ms. A late, real pair can
  // now settle, while the never-seen case above must stop and not save.
  fresh();surface(24,630);surface(0,1565);assert(h.enabled() && pivot());
  surface(7,45);surface(24,215);assert.match(h.log,/P ms=12[5-9][0-9]/);
  assert(h.enabled() && pins().every(x=>x>0));button();assert(!h.enabled());
  fresh();surface(255,100);surface(0,255);assert.deepEqual(pins(),[0,0]);
  button(70,250);assert(!h.enabled());assert.match(h.log,/Stopped by button/);
  fresh();surface(255,100);surface(0,920);assert(!h.enabled());
  assert.match(h.log,/Turn timeout move=3 ms=51[1-5] mask=0/);
  fresh();surface(255,100);surface(0,802);surface(7,48);surface(14,50);
  surface(24,750);surface(255,1600);assert.match(h.log,/Mapped route/);
  assert.equal(nv.memory[661]&3,3);reset();launch();
  surface(255,100);surface(0,405);surface(7,40);surface(24,900);surface(255,1600);
  assert.match(h.log,/Replay ms/);assert(h.red()&&!h.enabled());
  console.log('PASS: loaded turn limits, braking, late arrival and cold replay');
} else if(updated) {
  // Test 11. A single, stationary-only left pulse must match the loaded
  // dead-end start, brake the other wheel first, and never write a route.
  nv.memory.fill(255);reset();
  send('u');assert(!h.enabled());
  send('j');send('u');assert(!h.enabled());
  h.advance(230);
  assert(h.serial.writeByte(117));h.advance(34);assert.deepEqual(pins(),[-180,0]);
  h.advance(72);assert.deepEqual(pins(),[-172,172]);
  h.advance(68);assert.deepEqual(pins(),[-150,150]);
  h.advance(88);assert(!h.enabled());send('u');assert(!h.enabled());
  for(const cmd of ['x','D2']) {
    send('j');h.advance(300);send('u');assert(h.enabled());
    if(cmd==='x')send('x');else button(65,340);
    assert(!h.enabled());
  }
  assert(nv.memory.every(x=>x===255));assert(!h.log.includes('Run:'));
  console.log('PASS: Test 11 loaded left pulse, interlock, one-shot, cancel, no writes');
  // The old firmware stopped at 476 ms without seeing the stripe.
  for(const lock of [true,false]) {
    fresh();surface(24,700);surface(255,110);surface(0,731);
    assert.deepEqual(pins(),[-172,172]);
    if(lock) {
      surface(3,60);surface(14,25);surface(24,250);
      assert.match(h.log,/P ms=6[0-8]\d/);expectPWM(trial);
    } else {
      surface(0,150);assert(!h.enabled());
      assert.match(h.log,/Turn timeout move=3 ms=60[1-4] mask=0/);
      assert.equal(nv.memory[659],255);
    }
  }
  // The long left sweep on run 3 was followed by another straight,
  // but the old J event merged both legs. Exercise the mirror as well.
  function recoveredBend(mirror, blankMs=300, returnPair=true) {
    const side=bits=>mirror?parseInt(bits.toString(2).padStart(8,'0').split('').reverse().join(''),2):bits;
    for(const bits of [28,30,14,15,15,7,7,7,7,7,7,14,14,15,15,3]) surface(side(bits),80);
    surface(0,blankMs);surface(side(returnPair?3:1),60);surface(side(14),60);
    surface(24,15);assert.deepEqual(pins(),[0,0]);surface(24,160);
  }
  for(const mirror of [false,true]) {
    fresh();surface(24,240);recoveredBend(mirror);
    assert.deepEqual(h.log.match(/exits=\d+ move=\d/g),[mirror?'exits=2 move=1':'exits=8 move=3']);
    assert.match(h.log,/P ms=3\d\d/);expectPWM(trial);
    surface(24,1100);surface(255,2000);assert.match(h.log,/Mapped route/);
    assert.equal(nv.memory[660],1);assert.equal(nv.memory[661]&3,mirror?1:3);
    reset();launch();surface(24,240);recoveredBend(mirror);
    surface(24,1100);surface(255,2000);assert.match(h.log,/Replay ms/);assert(!h.enabled());
  }
  for(const [ms,pair] of [[110,true],[300,false]]) {
    fresh();recoveredBend(false,ms,pair);
    assert(!h.log.includes('J cm='));expectPWM(trial);
  }
  console.log('PASS: Test 11 late and absent tape, recovered corners, saved replay, drift guards');
  // Approximate Test 11 run 3 with a simulated stripe AFTER the real stop.
  // Confirm both spur cancellations and two saved rights across reboot.
  function masksRun3() {
   for (const bits of [28,30,14,15,15,7,7,7,7,7,7,14,14,15,15,3,0,0,0,0,3,14,24,24,24]){
    surface(bits,80);
   }
  }
  fresh();surface(24,850);surface(255,110);surface(0,716);surface(7,35);surface(24,1020);
  surface(0,960);surface(3,65);surface(24,870);
  surface(254,160);surface(7,230);surface(14,60);surface(28,85);surface(24,1700);
  surface(255,160);surface(0,562);surface(3,40);surface(24,128);masksRun3();
  surface(24,995);surface(0,256);assert.deepEqual(pins(),[-180,0]);surface(0,1220);surface(3,65);surface(24,1160);
  surface(248,110);surface(0,610);surface(224,48);surface(24,1240);
  surface(248,140);surface(24,1450);surface(255,2080);
  
  assert.deepEqual(h.log.match(/exits=\d+ move=\d/g),
    ['exits=10 move=3','exits=0 move=2','exits=3 move=0','exits=10 move=3',
     'exits=8 move=3','exits=0 move=2','exits=2 move=1','exits=3 move=0']);
  assert.match(h.log,/Mapped route/);assert(!h.log.includes("resynchronised"));
  assert.equal(nv.memory[660],2);assert.equal(nv.memory[661]&15,5);
  reset();launch();for(let i=0;i<2;i++){surface(24,i?1540:850);surface(255,110);surface(0,670);surface(224,50);surface(24,130)}
  surface(24,1350);surface(255,2200);assert.match(h.log,/Replay ms/);
  console.log('PASS: Test 11 two spurs, recovered corner and cold replay');
  // Test 4: allow slow rotation at a dead end even with nothing visible
  // at 960 ms. Verify the brake and U-turn pins before feeding tape back.
  for(const recover of [true,false]) {
    fresh();surface(24,780);surface(0,160);expectPWM(132);
    surface(0,45);assert.deepEqual(pins(),[0,0]);
    surface(0,1070);assert.deepEqual(pins(),[180,-180]);
    assert.match(h.log,/exits=0 move=2/);
    if(recover) {
      surface(0,305);surface(192,65);surface(48,60);
      assert(pivot());surface(24,160);expectPWM(trial);
      assert.match(h.log,/P ms=1[45][0-9][0-9]/);
    } else {
      surface(0,725);assert(!h.enabled());
      assert.match(h.log,/Turn timeout move=2 ms=165[1-9] mask=0 spin=R seen=0/);
      assert.equal(nv.memory[659],255);
    }
  }
  console.log('PASS: Test 4 delayed dead-end lock and hard stop without tape');
  // Test 10, both approaches to the first T after the dead-end U-turn.
  // The recorded samples are 80 ms apart. The final 14 -> 28 is a
  // simulated recovery after the old stop, not part of the recording.
  function returnT10(run) {
    fresh();surface(24,700);surface(255,145);surface(0,608);
    surface(3,68);surface(14,45);surface(24,run===1?1220:1090);
    surface(0,1250);surface(3,65);surface(24,64);
    const masks=run===1 ? [56,56,56,60,28,28,28,28,28,28,30,14,14,14,14,14,14,14,14,30,126]
                        : [56,56,56,28,28,28,28,28,28,14,14,14,14,14,30,126];
    for(const m of masks) surface(m,80);
    surface(255,run===1 ? 310 : 440);
  }
  for(const run of [1,2]) {
    returnT10(run);
    if(run===1) {surface(199,80);surface(135,80);surface(7,185);}
    else {surface(239,65);surface(199,205);}
    assert.deepEqual(pins(),[120,180]);
    assert.equal(h.log.match(/J cm=/g).length,2);
    assert(!h.red()); assert.equal(nv.memory[659],255);
    surface(7,35);surface(14,58);surface(28,170);
    assert.deepEqual(h.log.match(/exits=\d+ move=\d/g),
      ['exits=10 move=3','exits=0 move=2','exits=3 move=0']);
    assert(!/resynchronised|Line lost|covered|timeout/.test(h.log));
    surface(24,850);surface(255,2000);
    assert.match(h.log,/Mapped route/);
    assert.equal(nv.memory[660],1);assert.equal(nv.memory[661]&3,1);
    reset();launch();surface(24,1120);surface(255,120);surface(0,575);
    surface(224,70);surface(24,1500);surface(255,2000);
    assert.match(h.log,/Replay ms/);
    assert(h.red() && !h.enabled());
  }
  for(const stuck of [255,199,7,0]) {
    returnT10(2);
    if(stuck!==255) surface(199,115);
    surface(stuck,1350);
    assert(!h.enabled() && !h.red());
    assert.match(h.log,/Junction still covered|Line lost off side probe/);
    assert.equal(h.log.match(/J cm=/g).length,2);
    assert.equal(nv.memory[659],255);
  }
  function approachOppositeSpur() {
    fresh();surface(24,700);surface(31,120);surface(24,315);
    surface(0,320);surface(7,48);surface(24,1280);
    surface(255,145);surface(0,608);surface(3,68);surface(14,45);surface(24,1020);
    surface(0,1250);surface(3,65);surface(24,780);
    surface(248,140);surface(24,1350);
    surface(0,1250);surface(3,65);surface(24,800);
  }
  // Coming back from the opposite spur, the displaced stripe is on
  // the right and the known arm is on the left. Leave routing to the map.
  approachOppositeSpur();
  surface(255,420);surface(227,170);surface(224,120);
  assert.deepEqual(pins(),[180,120]);
  surface(112,65);surface(56,85);
  assert.deepEqual(h.log.match(/exits=\d+ move=\d/g),
    ['exits=9 move=3','exits=10 move=3','exits=0 move=2',
     'exits=3 move=0','exits=0 move=2','exits=9 move=3']);
  assert(!/resynchronised|Line lost|covered|timeout/.test(h.log));
  console.log('PASS: Test 10 delayed T, both stops, bounded recovery, route save and cold replay');
  // Test 9: hold a moderate offset to reproduce the long 92/164
  // stretch. Keep the differential even when the outer wheel saturates.
  for(const mask of [14,112]) {
    fresh();surface(24,400);expectPWM(150);
    surface(mask,300);
    const pair=pins();
    assert.deepEqual(pair,mask===14?[120,184]:[184,120]);
    surface(24,170);expectPWM(144);
    surface(24,160);assert(pins().every(x=>x>144 && x<150));
    surface(24,140);expectPWM(150);
    surface(255,100);expectPWM(144);
    surface(0,120);expectPWM(132);
    surface(0,150);assert(pivot());assert.match(h.log,/exits=10 move=3/);
  }
  console.log('PASS: Test 9 loaded steering, cruise ramp, full bar and approach');
  // Full tape lingered into Parking. A partly covered bar cannot
  // decide Straight, trigger reverse, count a turn or commit a finish.
  for (const clear of [0,24,60,null]) {
    fresh();surface(24,600);surface(255,480);
    surface(225,60);expectPWM(150);
    surface(247,70);expectPWM(150);
    assert(!h.red() && !h.log.includes('J cm='));
    if(clear===null) {
      surface(247,140);assert(!h.enabled());
      assert.match(h.log,/Junction still covered mask=247/);
      assert(!h.log.includes('J cm='));
      send('l');h.advance(180);assert.match(h.log,/Stop code=13/);
    } else {
      surface(clear,90);assert(!pivot());surface(clear,200);assert(pivot());
      assert.match(h.log,clear?/exits=11 move=3/:/exits=10 move=3/);
    }
    assert.equal(nv.memory[659],255);
  }
  console.log('PASS: Test 9 partial bar clears into T or cross, blocked case stops without saving');
  // Test 8: return to a known T from its short left spur. Telemetry
  // samples are 80 ms apart. Inject plausible intermediate masks and
  // repeat the case with no extra readings and a sustained real cross.
  function approachReturnT() {
    fresh();surface(24,700);surface(255,145);surface(0,608);
    surface(3,68);surface(14,45);surface(24,1020);
    surface(0,1250);surface(3,65);surface(24,64);
    for (const mask of [120,112,112,112,56,56,28,30,126]) surface(mask,80);
  }
  for (const [extra,ms] of [[0,0],[63,22],[255,22],[255,70],[255,130]]) {
    approachReturnT();
    surface(254,ms>95?20:100);surface(extra,ms);surface(143,70);surface(7,190);
    surface(14,55);surface(28,85);
    assert.deepEqual(h.log.match(/exits=\d+ move=\d/g),
      ['exits=10 move=3','exits=0 move=2',ms===130?'exits=11 move=3':'exits=3 move=0']);
    assert(!/resynchronised|Line lost|timeout/.test(h.log));
    if(ms===130) assert(pivot());
    else {
      surface(24,830);surface(255,2000);
      assert.match(h.log,/Mapped route/);
      assert.equal(nv.memory[660],1);assert.equal(nv.memory[661]&3,1);
    }
  }
  // An edge dropping out just before alignment must not quietly turn
  // the robot back to START. Demand two centre tips or stop.
  for(const recover of [true,false]) {
    approachReturnT();
    surface(254,115);surface(143,80);surface(7,65);surface(0,145);
    assert.deepEqual(pins(),[-150,150]);
    if (recover) {
      surface(14,50);surface(24,200);expectPWM(trial);
      assert.match(h.log,/exits=3 move=0/);
    } else {
      surface(0,155);assert(!h.enabled());
      assert.match(h.log,/Line lost off side probe/);
      assert.equal(h.log.match(/J cm=/g).length,2);assert.equal(nv.memory[659],255);
    }
  }
  // A cross known from the first approach must keep its left exit
  // even on a short skewed crossing. New-arm filtering is for a T.
  fresh();surface(24,700);surface(255,120);surface(24,315);
  surface(0,320);surface(7,48);surface(24,1020);
  surface(0,1250);surface(3,65);surface(24,780);
  surface(254,145);surface(255,22);surface(24,310);
  assert.deepEqual(h.log.match(/exits=\d+ move=\d/g),
    ['exits=11 move=3','exits=0 move=2','exits=11 move=3']);
  // Arrive from the other spur. Leave a frontier behind the T so the
  // map sends us back there instead of ending exploration at START.
  approachOppositeSpur();
  surface(127,110);surface(255,25);surface(241,70);surface(224,190);
  surface(112,55);surface(56,85);
  assert.deepEqual(h.log.match(/exits=\d+ move=\d/g),
    ['exits=9 move=3','exits=10 move=3','exits=0 move=2',
     'exits=3 move=0','exits=0 move=2','exits=9 move=3']);
  assert(!/resynchronised|Line lost|timeout/.test(h.log));
  console.log('PASS: Test 8 transient arms from both sides, confirmed cross, known cross and bounded edge recovery');
  // Test 7: a hard U-turn can sweep directly to 240. The outgoing
  // stripe then separates from the right arm (199) and slides to 7.
  function returnT7(direct) {
    fresh();surface(24,700);surface(255,145);surface(0,608);
    surface(3,68);surface(14,45);surface(24,1020);
    surface(0,1250);surface(3,65);surface(24,64);
    if(!direct) surface(112,10);
    for(const mask of [240,224,240,112,112,56,60,28,28,126]) surface(mask,80);
    surface(254,90);surface(199,80);surface(7,205);
    assert.deepEqual(pins(),[-150,150]);
    assert.deepEqual(h.log.match(/exits=\d+ move=\d/g),['exits=10 move=3','exits=0 move=2']);
  }
  for(const delay of [65,145]) {
    returnT7(delay===145);
    surface(14,delay);assert.deepEqual(pins(),[-150,150]);
    surface(24,235);expectPWM(trial);
    assert.match(h.log,/exits=3 move=0/);
    assert(!/resynchronised|Line lost|timeout/.test(h.log));
    surface(24,850);surface(255,2000);
    assert.match(h.log,/Mapped route/);assert.equal(nv.memory[661]&3,1);
  }
  // The extra time is conditional. Even a stuck inner pair must stop.
  for(const mask of [0,7,8,112,199,14]) {
    returnT7(false);surface(mask,mask===14 ? 310 : 190);
    assert(!h.enabled());assert.equal(nv.memory[659],255);
    assert.match(h.log,mask===14 ? /Line lost off side probe ms=26[0-3] mask=14/ :
                                  /Line lost off side probe ms=14[5-8] mask=/);
    assert.equal(h.log.match(/J cm=/g).length,2);
  }
  // Reverse the drift direction while approaching the same T.
  fresh();surface(24,900);surface(255,110);surface(0,555);surface(7,23);
  surface(24,810);surface(0,880);surface(3,45);surface(24,700);
  surface(248,160);surface(240,80);surface(224,130);
  surface(112,155);assert.deepEqual(pins(),[150,-150]);
  surface(24,200);expectPWM(trial);assert.match(h.log,/exits=3 move=0/);
  console.log('PASS: Test 7 split return, both drift directions, limit and no phantom exits');
  // Test 6: returning to a T, the right branch clears and the same
  // straight stripe drifts to 15 -> 7. Compare with a real cross.
  for(const cross of [false,true]) {
    fresh();surface(24,880);surface(255,120);surface(0,600);
    surface(3,75);surface(14,65);surface(24,1000);
    surface(0,1170);surface(15,65);surface(24,780);
    assert.match(h.log,/exits=10 move=3[\s\S]*exits=0 move=2[\s\S]*P ms=10\d\d/);
    surface(254,cross?45:145);
    if(cross) surface(255,120);
    surface(15,80);surface(7,170);
    assert.deepEqual(pins(),[-150,150]); // brief correction before deciding
    surface(14,22);surface(60,65);
    if(cross) {
      assert.match(h.log,/exits=11 move=3/);assert(pivot());
    } else {
      assert.match(h.log,/exits=3 move=0/);
      assert(!h.log.includes('resynchronised'));
      surface(24,240);expectPWM(trial);
      surface(24,740);surface(255,2000);
      assert.match(h.log,/Mapped route/);assert.equal(nv.memory[661]&3,1);
    }
  }
  console.log('PASS: Test 6 straight stripe on left edge vs independent cross, mapped shortcut');
  // Test 5: a slow successful left at the T, followed by a dead end.
  // Also check the mirror case. Use the real motor pins to verify brake,
  // breakaway, sweep, late assistance, and centre-triggered braking.
  for(const dir of [-1,1]) {
    const tip=dir<0?1:128, edge=dir<0?7:224;
    fresh();surface(24,760);surface(dir<0?255:248,110);
    surface(0,605);surface(edge,120);surface(24,970);
    assert.match(h.log,/P ms=5[0-9][0-9]/);
    surface(0,202);assert.deepEqual(pins(),[0,0]);
    surface(0,90);assert.deepEqual(pins(),[172*dir,-172*dir]);
    surface(0,260);assert.deepEqual(pins(),[150*dir,-150*dir]);
    surface(0,540);assert.deepEqual(pins(),[180*dir,-180*dir]);
    surface(tip,20);assert.deepEqual(pins(),[180*dir,-180*dir]);
    surface(0,45);assert.deepEqual(pins(),[180*dir,-180*dir]);
    surface(edge,58);assert(pivot());surface(24,5);assert.deepEqual(pins(),[0,0]);
    surface(0,6);assert.deepEqual(pins(),[180*dir,-180*dir]); // a brush cannot end the turn
    surface(24,175);expectPWM(trial);
    assert.match(h.log,/exits=0 move=2[\s\S]*P ms=1[0-2][0-9][0-9]/);
  }
  console.log('PASS: Test 5 mirrored dead ends, controlled assist, tape latch and relaunch');
  // The last restart saw a left branch with a straight exit. Old tape
  // departed to the right, then 3 -> 7 -> 12 arrived just before 585 ms.
  for(const recover of [true,false]) {
    fresh();surface(31,130);surface(28,260);
    assert.match(h.log,/exits=9 move=3/);
    surface(112,78);surface(224,80);surface(128,72);surface(0,94);
    surface(3,80);surface(7,80);surface(12,80);
    assert.deepEqual(pins(),[-150,150]);
    if(recover) {
      surface(24,150);expectPWM(trial);
      assert.match(h.log,/P ms=6[0-8][0-9]/);
    } else {
      surface(12,180);assert(!h.enabled());
      assert.match(h.log,/Turn timeout move=3 ms=68[6-9] mask=12/);
    }
  }
  console.log('PASS: Test 4 slow left requires both centre tips, no indefinite spin');
  // New motors, Test 3. The manual restart had only one centre tip on tape.
  nv.memory.fill(255);reset();calib();surface(12);button(65,500);
  assert(!h.enabled());assert.match(h.log,/Start blocked/);
  launch();assert(h.enabled());
  // A late stripe from the correct side buys just enough time to centre.
  // The same timing on bare floor, the wrong side or a stuck tip must fail.
  for(const [branch,edge,success] of [[31,7,true],[248,224,true],[31,224,false],[31,0,false]]) {
    fresh();surface(branch,110);surface(0,590);
    assert(pivot());
    surface(edge,edge===0 ? 230 : 82);
    if(success) {
      assert(pivot());surface(24,140);
      assert.match(h.log,/P ms=5[0-8][0-9]/);expectPWM(trial);
    } else {
      surface(24,110);
      assert(!h.enabled());assert.match(h.log,/Turn timeout/);
    }
  }
  fresh();surface(31,110);surface(0,590);surface(7,260);
  assert(!h.enabled());assert.match(h.log,/Turn timeout/);
  console.log('PASS: centred launch, late left/right stripe, blank, wrong side and bounded timeout');
  // Recreate the T -> left spur -> dead end -> return. In the recording
  // the mask narrows from 248 to 224, then disappears off the right edge.
  for(const recover of [true,false]) {
    fresh();surface(24,900);surface(255,110);surface(0,555);surface(7,23);
    surface(24,810);surface(0,880);surface(3,45);surface(24,700);
    assert.match(h.log,/exits=0 move=2/);
    surface(248,160);surface(240,80);assert(diff()>0);
    surface(224,120);assert.deepEqual(pins(),[150,-150]);
    if(recover) {
      surface(48,18);surface(24,140);
      assert.match(h.log,/exits=3 move=0/);
      assert(!h.log.includes('resynchronised'));expectPWM(trial);
      surface(24,850);surface(255,2000);
      assert.match(h.log,/Mapped route/);assert.equal(nv.memory[661]&3,1);
    } else {
      surface(128,180);assert(!h.enabled());
      assert.match(h.log,/Line lost off side/);assert.equal(nv.memory[659],255);
    }
  }
  console.log('PASS: drifting return T steers, confirms straight and saves shortcut, or stops without a lock');
  // A one-tip brush during a search must not restart forward travel
  // or reset the sweep deadline. A real centred stripe can end the search.
  for(const recover of [false,true]) {
    fresh();surface(48,80);surface(112,80);surface(224,80);surface(192,80);
    surface(128,80);surface(0,620);assert.deepEqual(pins(),[-150,150]);
    surface(8,30);surface(0,50);assert.deepEqual(pins(),[-150,150]);
    if(recover) {
      surface(24,14);assert.deepEqual(pins(),[0,0]);
      surface(24,140);expectPWM(trial);
    } else {
      surface(8,235);assert(!h.enabled());assert.match(h.log,/Line lost off side/);
    }
    assert(!h.log.includes('J cm='));
  }
  console.log('PASS: no false dead end after a one-tip brush during side search');
  // Test 2, both directions. The outer pair alone follows a sustained
  // lateral drift. A real extension across the centre still needs a vote.
  for(const mirror of [false,true]) {
    fresh();
    for(const bits of [28,14,14,7,7,3,7,14,28,24]) {
      const mask=mirror?parseInt(bits.toString(2).padStart(8,'0').split('').reverse().join(''),2):bits;
      surface(mask,80);
      assert(h.enabled() && pins().every(x=>x>0));
    }
    assert(!h.log.includes('J cm='));
    surface(14,80);surface(0x1f,110);surface(0,255);
    assert.match(h.log,/exits=8 move=3/);assert(pivot());
  }
  console.log('PASS: Test 2 drift and mirror stay in Follow, actual side exit still triggers');
  // Test 1. At the old 841 ms pivot entry the bot was already far beyond
  // the T. Inject a 110 ms strip and check actual wheel directions.
  fresh();surface(255,110);surface(0,148);expectPWM(132);
  surface(0,68);assert(pivot());surface(0,25);assert.deepEqual(pins(),[-150,150]);
  assert.match(h.log,/exits=10 move=3/);
  surface(0,40);surface(0x18,36);assert(pivot()); // early brush
  surface(0,150);surface(8,40);assert(pivot());
  surface(0x18,24);assert.deepEqual(pins(),[0,0]); // short brake
  surface(0x18,48);expectPWM(150);surface(0x18,65);expectPWM(trial);
  surface(0x18,1800);surface(255,2200);assert(h.red() && !h.enabled());
  assert.match(h.log,/Mapped route/);assert.equal(nv.memory[661]&3,3);
  reset();send('v');assert.match(h.log,/Plan D\d+G\d+#\d+/);
  launch();expectPWM(132); // first turn close to START
  surface(255,110);surface(0,220);assert.deepEqual(pins(),[-150,150]);
  surface(0,240);surface(0x18,75);assert(!pivot());
  surface(0x18,250);expectPWM(183); // mapped long final straight
  surface(0x18,1000);expectPWM(132); // brake into goal
  surface(255,2200);assert.match(h.log,/Replay ms/);
  assert(h.red() && !h.enabled());
  console.log('PASS: Test 1 T, early lock rejected, mapped left, reboot, replay acceleration and braking');
  fresh();
  surface(255,141);assert(diff()>0);
  surface(255,30);assert(diff()<0);
  surface(255,32);assert(diff()>0);
  surface(0x18,200);assert(pivot());assert.match(h.log,/exits=11 move=3/);
  console.log('PASS: wide cross, balanced sweep, left exit');
} else {
fresh();
surface(255,160); assert(diff()>0 && !h.red());
surface(255,60); assert(diff()<0 && !h.red());
surface(255,60); assert(diff()>0 && !h.red());
surface(0x18,580);
assert(h.enabled() && pivot() && !h.red() && nv.memory[659]!==routeTag);
assert.match(h.log,/exits=11 move=3/);
// Test 3: a 376 ms centre brush must not release the pivot. Even after
// the minimum, A2 or one centre tip alone cannot lock the new heading.
surface(0,265);surface(0x18,65);assert(pivot());
surface(4,160);surface(8,50);assert(pivot());
surface(0x18,40);assert(!pivot());
console.log('PASS: 280 ms crossing, balanced forward sweep, left exit, no route commit');
surface(0x18,600);surface(255,2750);
assert.equal(nv.memory[660],1);
reset();send('v');assert.match(h.log,/Plan D\d+G\d+#\d+/);assert(!h.enabled());
launch();surface(255,80);expectPWM(200);
surface(255,265);surface(0x18,460);assert(pivot());expectPWM(220);
surface(0x18,180);
assert(!h.red() && h.enabled() && pivot());
surface(0,450);expectPWM(170);surface(0x18,100);assert(!pivot());
surface(0x18,600);surface(255,2750);
assert(h.red() && !h.enabled());assert.match(h.log,/Replay ms/);
console.log('PASS: replay survives a 345 ms crossing before the last saved turn');
}
// A right branch plus a straight exit teaches Straight under left-first exploration.
// After reboot a full cross on the same approach must replay that saved choice.
fresh();surface(0xf8,35);surface(0x18,910);
assert.match(h.log,/exits=3 move=0/);
surface(0x18,600);surface(255,2750);
assert.equal(nv.memory[659],routeTag);assert.equal(nv.memory[660],1);
reset();launch();surface(255,280);surface(0x18,150);
assert(h.enabled() && !pivot() && !h.red());
surface(0x18,600);surface(255,2750);
assert(h.red() && !h.enabled());assert.match(h.log,/Replay ms/);
console.log('PASS: stored straight turn survives a full cross and reaches the finish');
fresh(); surface(255,345); assert(!h.red());
surface(0x18,loaded?265:updated?80:665);
assert(h.enabled() && pivot() && !h.red() && nv.memory[659]!==routeTag);
console.log('PASS: near-limit strip is a crossing, not a finish');
fresh(); surface(0x81,28);surface(0,loaded?475:updated?385:895);
assert(pivot() && !h.red()); assert.match(h.log,/exits=10 move=3/);
surface(0,updated?240:460);surface(0x18,loaded?135:60);
assert(h.enabled() && !pivot());
console.log('PASS: two tape ends with floor centre become a fork, turn, reacquire');
fresh();surface(0x03,30);surface(0,loaded?475:updated?385:895);
assert(pivot()); assert.match(h.log,/exits=8 move=3/);
console.log('PASS: edge pair after centre loss retains the corner');
fresh(); surface(0x18,20);mode(); assert(h.enabled());
surface(255,2750);
assert(h.red() && !h.enabled());assert.equal(nv.memory[659],routeTag);
const saved=nv.memory.slice(659,711);
reset();ask();assert.match(h.log,/MAIN: saved route/);
mode();ask();assert.match(h.log,/TRIAL: learn/);assert(!h.enabled());
launch();assert.match(h.log,/Run: dry from START/);
button();assert(!h.enabled());assert.deepEqual(nv.memory.slice(659,711),saved);
reset();assert.equal(ask(),'Stopped by button');assert.match(h.log,/MAIN: saved route/);
button(3050);assert.equal(nv.memory[624],0);assert.deepEqual(nv.memory.slice(659,711),saved);
reset();calib();launch();assert.match(h.log,/Run: replay/);
surface(255,2750);assert(h.red() && !h.enabled());
button(5050);assert.equal(nv.memory[624],0);
for(const off of [659,711,712]) assert.equal(nv.memory[off],0);
reset();calib();mode();assert.match(h.log,/No saved route/);assert(!h.enabled());
surface(0x18); button(2500,600);assert(!h.enabled());
console.log('PASS: mode lock, saved trial, abort preserves route, fault after reset, 3/5 s holds, no accidental start');

// A wide crossing must not be mistaken for the 40 cm finish square.
for(const mask of [0x07,0x00]) {
  fresh();surface(255,loaded?170:updated?245:600);assert(!h.red());
  surface(mask,30);
  assert(h.enabled() && !h.red() && nv.memory[659]!==routeTag);
  // Long box keeps Probe active to ~841ms. Give the pivot its 435ms minimum.
  surface(0,loaded?485:updated?345:700);assert.match(h.log,/exits=10 move=3/);
  surface(0x18,updated?145:50);assert(h.enabled() && pins().every(x=>x>0));
}
fresh();surface(0x7f,950);
assert(!h.red() && nv.memory[659]!==routeTag);
console.log('PASS: skewed and late-clearing crossing exits realign and pivot; seven active sensors cannot finish');
for(const [bit,exit] of [[1,8],[128,2]]) {
  fresh();surface(bit===1?4:32,52);surface(bit,12);surface(0,updated?415:900);
  assert(h.enabled() && pivot());assert(h.log.includes('exits='+exit+' move='));
}
console.log('PASS: one persistent outer sensor after 52 ms of floor centre captures either corner');
fresh();h.d.setPin(2,false);h.advance(34);h.d.setPin(2,true);h.advance(60);
assert(h.enabled());button(65);assert(!h.enabled());assert.equal(ask(),'Stopped by button');
reset();launch();reset();
if(updated) assert.match(h.log,/Boot after interrupted run/);
ask();assert(h.log.includes('Previous run ended without a recorded stop'));
console.log('PASS: short D2 pulse ignored, deliberate stop accepted, interrupted run visible after reset');

// Test 2: the original corridor returns at about 1.5 seconds.
fresh(); surface(0x1f,updated?110:310);surface(0x18,loaded?470:updated?350:600);assert(pivot());
surface(0,1150);surface(0x18,450);
assert(!h.enabled() && !h.red() && nv.memory[659]!==routeTag);
assert.match(h.log,/Turn timeout/);
console.log('PASS: missed quarter stops before a 1500 ms false lock');
