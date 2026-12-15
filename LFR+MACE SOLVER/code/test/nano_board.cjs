// Shared 16 MHz Nano with eight analog inputs, serial, PWM and persistent EEPROM.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
function localAvr8js() {
  const local=path.join(process.env.USERPROFILE || '', 'AppData','Local','Temp','MeshmerizeTools','verify-avr','sim','package','dist','cjs','index.js');
  return process.env.USERPROFILE && fs.existsSync(local) ? local : 'avr8js';
}
const {CPU, avrInstruction, AVRTimer, timer0Config, timer1Config, timer2Config, AVRIOPort, portBConfig, portCConfig, portDConfig, AVRADC, adcConfig, AVREEPROM, EEPROMMemoryBackend, eepromConfig, AVRUSART, usart0Config} = require(process.env.AVR8JS || localAvr8js());
function loadHex(hex) {
  const program = new Uint8Array(32768).fill(255);
  let base=0, eof=false;
  for(const row of fs.readFileSync(hex,'utf8').trim().split(/\r?\n/)) {
    const r=Buffer.from(row.slice(1),'hex'), addr=r.readUInt16BE(1);
    assert(!eof && row[0]===':' && r.length===r[0]+5 && (r.reduce((a,b)=>a+b,0)&255)===0);
    if(r[3]===0) { assert(base+addr+r[0]<=30720);program.set(r.subarray(4,-1),base+addr); }
    else if(r[3]===1) eof=true;
    else if(r[3]===2) base=r.readUInt16BE(4)*16;
    else if(r[3]===4) base=r.readUInt16BE(4)*65536;
    else assert([3,5].includes(r[3]));
  }
  assert(eof);
  return program;
}
function boot(program,nv,profile='normal') {
  const cpu=new CPU(new Uint16Array(program.buffer),2048);
  const b=new AVRIOPort(cpu,portBConfig),d=new AVRIOPort(cpu,portDConfig);
  new AVRIOPort(cpu,portCConfig);
  for(const cfg of [timer0Config,timer1Config,timer2Config]) new AVRTimer(cpu,cfg);
  new AVREEPROM(cpu,nv,eepromConfig);
  const adc=new AVRADC(cpu,adcConfig);
  const serial=new AVRUSART(cpu,usart0Config,16000000);
  let log='',minSP=2303;
  serial.onByteTransmit=v=>{log+=String.fromCharCode(v)};
  d.setPin(2,true);d.setPin(3,profile!=='safe');b.setPin(3,true);
  let target=0;
  function advance(ms) {
    target+=ms*16000;
    while(cpu.cycles<target){avrInstruction(cpu);cpu.tick();}
    minSP=Math.min(minSP,cpu.SP);
  }
  function press(){d.setPin(2,false);advance(65);d.setPin(2,true);}
  const data=cpu.data;
  const enabled=()=>!!(data[0x2b]&16);
  const red=()=>!!(data[0x25]&16);
  return {b,d,adc,serial,advance,press,data,enabled,red,get log(){return log;},get minSP(){return minSP;}};
}
module.exports={EEPROMMemoryBackend,loadHex,boot};
