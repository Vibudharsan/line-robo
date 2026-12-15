// Exercise the production HEX via Serial, the real D2 input, EEPROM and PWM.
const assert=require('node:assert/strict');
const path=require('node:path');
const {loadHex,boot,EEPROMMemoryBackend}=require('./nano_board.cjs');
const program=loadHex(process.argv[2] || path.resolve(__dirname,'../build/verified-nano/Meshmerize.ino.hex'));
const white=[918,898,891,882,881,881,903,923],black=[994,993,993,994,993,992,995,996];
const nv=new EEPROMMemoryBackend(1024);
let board;
function reset() {
  board=boot(program,nv);
  board.advance(70);
  assert(!board.enabled());
}
function send(c,ms=150) {
  assert(board.serial.writeByte(c.charCodeAt(0)));
  board.advance(ms);
}
function line(mask) {
  for(let i=0;i<8;++i) board.adc.channelValues[i]=(mask&(1<<(7-i))?white[i]:black[i])*5/1024;
}
function tap(ms) { board.press(); board.advance(ms); }
function raw() {
  if(!board.enabled()) return [0,0];
  const d=board.data,pb=d[0x25],pd=d[0x2b],timer=d[0x44];
  const a=(timer&32)?d[0x48]:(pd&32)?255:0;
  const b=(timer&128)?d[0x47]:(pd&64)?255:0;
  return [a*((pd>>7)-(pb&1)),b*(((pb>>1)&1)-((pb>>2)&1))];
}
function pulse(cmd,expected) {
  send(cmd,25);
  assert.deepEqual(raw(),expected);
  board.advance(850);
  assert.deepEqual(raw(),expected);
  board.advance(65);
  assert(!board.enabled(),'Wheel test did not time out');
}
// The first three captured pairs each failed on A0. The fourth is used for
// the drive tests. Exercise both sides of the 55-count limit on the Nano.
for(const span of [0,30,46,54,55,56]) {
  nv.memory.fill(255);
  reset();
  board.adc.channelValues.fill((900-span)*5/1024); tap(90);
  board.adc.channelValues.fill(900*5/1024); tap(270);
  assert.equal(nv.memory[0]===0xc1,span>=55);
  assert(!board.enabled());
  if(span<55) assert(board.log.includes('contrast '+span+' minimum 55'));
}
console.log('PASS: low contrast refused, 55 and 56 counts accepted');
nv.memory.fill(255);
reset();
line(255); tap(90); line(0); tap(270);
assert.equal(nv.memory[0],0xc1);
line(0x18); send('p');
assert.match(board.log,/00011000 error 0 READY/);
line(0x03); send('p'); assert.match(board.log,/11000000 error -\d+/);
line(0xc0); send('p'); assert.match(board.log,/00000011 error \d+/);

for(const mask of [0,255,0xe7,3,0xc0,0x81,0x24]) {
  line(mask); tap(330);
  assert(!board.enabled());
}
assert.equal((board.log.match(/Start blocked/g)||[]).length,7);
assert.equal(nv.memory[370],6,'Last stop must identify a rejected start');
const calibrated=nv.memory.slice();
line(0x18);
for(const c of 'abfy') { send(c); assert(!board.enabled()); }
send('m'); send('a'); send('x');
assert(!board.enabled());
send('m'); send('a'); tap(350);
assert(!board.enabled() && !board.log.includes('Run:'),'D2 cancellation launched the bot');
send('m'); pulse('a',[120,0]); send('1'); pulse('b',[0,120]); send('2');
assert.match(board.log,/Same wheel twice/);
pulse('f',[120,120]); send('x');
assert.deepEqual(nv.memory,calibrated);
console.log('PASS: seven invalid starts, explicit entry, x/D2 stops, duplicate wheel blocked');

// Physical observations 1/2 = left forward/back, 3/4 = right forward/back.
for(const [obsA,obsB] of [[1,3],[1,4],[2,3],[2,4],[3,1],[3,2],[4,1],[4,2]]) {
  nv.memory.set(calibrated);
  reset();
  const signA=obsA%2?1:-1,signB=obsB%2?1:-1;
  send('m');
  pulse('a',[120,0]); send(String(obsA));
  pulse('b',[0,120]); send(String(obsB));
  send('y'); assert.deepEqual(nv.memory,calibrated);
  pulse('f',[120*signA,120*signB]);
  assert.deepEqual(nv.memory,calibrated);
  send('y',140);
  assert.match(board.log,/Motor setup saved/);
  assert.deepEqual(nv.memory.slice(0,360),calibrated.slice(0,360));
  assert.deepEqual(nv.memory.slice(364),calibrated.slice(364));
  reset();
  function physical() {
    const [a,b]=raw();
    return obsA<3?[a*signA,b*signB]:[b*signB,a*signA];
  }
  // Deliberately offset by half a sensor at launch. The first command must
  // stay equal, then the physical left wheel should speed up on a right error.
  line(0x10); tap(236);
  assert.deepEqual(physical(),[120,120]);
  board.advance(17); assert.deepEqual(physical(),[120,120]);
  line(0x30); board.advance(50);
  let [l,r]=physical(); assert(l>r && r>0,'Wrong correction to the right');
  line(0x0c); board.advance(50);
  [l,r]=physical(); assert(r>l && l>0,'Wrong correction to the left');
  // Drop the line later than the old 100 ms guard. No search or U-turn.
  line(0);
  for(let t=0;t<255;t++) {
    board.advance(1);
    assert(physical().every(v=>v>=0),'Reversed after losing the start line');
  }
  assert(!board.enabled());
  assert.match(board.log,/Start line lost/);
  console.log('PASS: A='+obsA+' B='+obsB+' check, save, reset, forward launch, steering, line-loss stop');
}
// The last saved setting reverses both channels. Damage its CRC and make
// sure the firmware ignores the corrupt correction and keeps calibration.
nv.memory[363]^=1;
nv.memory[290]=0;
reset(); line(0x18); tap(236);
assert.deepEqual(raw(),[120,120]);
console.log('PASS: invalid motor data falls back to factory pins');
