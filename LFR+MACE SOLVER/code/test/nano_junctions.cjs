// Drive the compiled Nano via A7..A0 (physical left to right), D2 and D11.
const assert=require('node:assert/strict');
const path=require('node:path');
const {loadHex,boot,EEPROMMemoryBackend}=require('./nano_board.cjs');
const program=loadHex(process.argv[2] || path.resolve(__dirname,'../build/verified-nano/Meshmerize.ino.hex'));
const nv=new EEPROMMemoryBackend(1024);
let h;
function reset() { h=boot(program,nv); h.advance(80); assert(!h.enabled()); }
function surface(mask,ms=0) {
  for(let i=0;i<8;i++) h.adc.channelValues[7-i]=((mask>>i)&1?100:900)*5/1024;
  h.advance(ms);
}
function button(ms=70,wait=90){h.d.setPin(2,false);h.advance(ms);h.d.setPin(2,true);h.advance(wait);}
function mode(){h.b.setPin(3,false);h.advance(65);h.b.setPin(3,true);h.advance(65);}
function ask(){assert(h.serial.writeByte(63));h.advance(200);return h.log.split('Last recorded fault: ').at(-1).trim();}
function calib(){surface(255);button();surface(0);button(65,270);assert.equal(nv.memory[0],0xc1);}
function launch(){surface(0x18);button(65,550);assert(h.enabled());}
function fresh(){nv.memory.fill(255);reset();calib();launch();}
function pivot(){return h.enabled() && !!(h.data[0x25]&5);}
function diff(){return h.data[0x48]-h.data[0x47];}
fresh();
surface(255,160); assert(diff()>0 && !h.red());
surface(255,60); assert(diff()<0 && !h.red());
surface(255,60); assert(diff()>0 && !h.red());
surface(0x18,580);
assert(h.enabled() && pivot() && !h.red() && nv.memory[64]!==0xd2);
assert.match(h.log,/exits=11 move=3/);
// Test 3: a 376 ms centre brush must not release the pivot. Even after
// the minimum, A2 or one centre tip alone cannot lock the new heading.
surface(0,265);surface(0x18,65);assert(pivot());
surface(4,160);surface(8,50);assert(pivot());
surface(0x18,40);assert(!pivot());
console.log('PASS: 280 ms crossing, balanced forward sweep, left exit, no route commit');
surface(0x18,600);surface(255,1500);
assert.equal(nv.memory[65],1);
reset(); launch();surface(255,345);surface(0x18,640);
assert(!h.red() && h.enabled() && pivot());
surface(0,450);surface(0x18,100);assert(!pivot());
surface(0x18,600);surface(255,1500);
assert(h.red() && !h.enabled());assert.match(h.log,/Replay ms/);
console.log('PASS: replay survives a 345 ms crossing before the last saved turn');
// A right branch plus a straight exit teaches Straight under left-first exploration.
// After reboot a full cross on the same approach must replay that saved choice.
fresh();surface(0xf8,35);surface(0x18,910);
assert.match(h.log,/exits=3 move=0/);
surface(0x18,600);surface(255,1500);
assert.equal(nv.memory[64],0xd2);assert.equal(nv.memory[65],1);
reset();launch();surface(255,280);surface(0x18,150);
assert(h.enabled() && !pivot() && !h.red());
surface(0x18,600);surface(255,1500);
assert(h.red() && !h.enabled());assert.match(h.log,/Replay ms/);
console.log('PASS: stored straight turn survives a full cross and reaches the finish');
fresh(); surface(255,345); assert(!h.red());
surface(0x18,665);
assert(h.enabled() && pivot() && !h.red() && nv.memory[64]!==0xd2);
console.log('PASS: near-limit strip is a crossing, not a finish');
fresh(); surface(0x81,28);surface(0,895);
assert(pivot() && !h.red()); assert.match(h.log,/exits=10 move=3/);
surface(0,460);surface(0x18,60);
assert(h.enabled() && !pivot());
console.log('PASS: two white ends with dark centre become a fork, turn, reacquire');
fresh();surface(0x03,30);surface(0,895);
assert(pivot()); assert.match(h.log,/exits=8 move=3/);
console.log('PASS: edge pair after centre loss retains the corner');
fresh(); surface(0x18,20);mode(); assert(h.enabled());
surface(255,1500);
assert(h.red() && !h.enabled());assert.equal(nv.memory[64],0xd2);
const saved=nv.memory.slice(64,116);
reset();ask();assert.match(h.log,/MAIN: saved route/);
mode();ask();assert.match(h.log,/TRIAL: learn/);assert(!h.enabled());
launch();assert.match(h.log,/Run: dry from START/);
button();assert(!h.enabled());assert.deepEqual(nv.memory.slice(64,116),saved);
reset();assert.equal(ask(),'Stopped by button');assert.match(h.log,/MAIN: saved route/);
button(3050);assert.equal(nv.memory[0],0);assert.deepEqual(nv.memory.slice(64,116),saved);
reset();calib();launch();assert.match(h.log,/Run: replay/);
surface(255,1500);assert(h.red() && !h.enabled());
button(5050);assert.equal(nv.memory[0],0);
for(const off of [64,290,300]) assert.equal(nv.memory[off],0);
reset();calib();mode();assert.match(h.log,/No saved route/);assert(!h.enabled());
surface(0x18); button(2500,600);assert(!h.enabled());
console.log('PASS: mode lock, saved trial, abort preserves route, fault after reset, 3/5 s holds, no accidental start');

// Both of these previously reached finish() at a crossing while parking.
for(const mask of [0x07,0x00]) {
  fresh();surface(255,600);assert(!h.red());
  surface(mask,30);
  assert(h.enabled() && !h.red() && nv.memory[64]!==0xd2);
  surface(0,530);assert.match(h.log,/exits=10 move=3/);
  surface(0x18,50);assert(h.enabled() && !pivot());
}
fresh();surface(0x7f,950);
assert(!h.red() && nv.memory[64]!==0xd2);
console.log('PASS: skewed and late-black crossing exits realign and pivot; seven white cannot finish');
for(const [bit,exit] of [[1,8],[128,2]]) {
  fresh();surface(bit===1?4:32,52);surface(bit,12);surface(0,900);
  assert(h.enabled() && pivot());assert(h.log.includes('exits='+exit+' move='));
}
console.log('PASS: one persistent outer sensor after 52 ms of dark centre captures either corner');
fresh();h.d.setPin(2,false);h.advance(34);h.d.setPin(2,true);h.advance(60);
assert(h.enabled());button(65);assert(!h.enabled());assert.equal(ask(),'Stopped by button');
reset();launch();reset();ask();assert(h.log.includes('Previous run ended without a recorded stop'));
console.log('PASS: short D2 pulse ignored, deliberate stop accepted, interrupted run visible after reset');

// Test 2: the original corridor returns at about 1.5 seconds.
fresh(); surface(0x1f,310);surface(0x18,600);assert(pivot());
surface(0,1150);surface(0x18,450);
assert(!h.enabled() && !h.red() && nv.memory[64]!==0xd2);
assert.match(h.log,/Turn timeout/);
console.log('PASS: missed quarter stops before a 1500 ms false lock');
