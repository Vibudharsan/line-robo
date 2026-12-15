// Drive the real Nano HEX in avr8js. This host-only model uses the tape layout
// from course_test.cpp, never supplies coordinates or a route to the Nano.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {EEPROMMemoryBackend,loadHex,boot}=require('./nano_board.cjs');
const [hex=path.resolve(__dirname,'../build/verified-nano/Meshmerize.ino.hex'),fixture='dec12',left='0.305',right='0.305',profile='normal',surface='ideal',lag='0'] = process.argv.slice(2);
const response=1/(1+Number(lag)); // optional first-order wheel lag in ms
assert(response>0 && response<=1);
assert(['normal','safe','explore'].includes(profile),'Select normal, safe or explore');
assert(['ideal','measured'].includes(surface),'Select ideal or measured sensor readings');
// Last complete 500 kHz sensor_check sample. Only the simulator uses these values.
const white=surface==='measured' ? [918,898,891,882,881,881,903,923] : Array(8).fill(100);
const black=surface==='measured' ? [994,993,993,994,993,992,995,996] : Array(8).fill(900);
assert([left,right].every(n=>Number.isFinite(+n)&&+n>0),'Both wheel scales must be positive');
const program=loadHex(hex);
const source=fs.readFileSync(process.env.COURSE_FIXTURE || path.join(__dirname,'course_test.cpp'),'utf8');
const compact=fixture==='dec12';
assert(compact || ['example','shortcut','practice'].includes(fixture));
// Approximate centre lines from the annotated 90 cm board, rotated for a west
// start. The front optics start at the tape tip. Stub ends include tape caps.
const [points,edges]=compact ? [
  [[90,50],[68,50],[68,63.5],[32,50],[32,61],[2,50],[32,35],
   [2,35],[2,16],[32,16],[32,26],[32,3],[63,16],[63,31],[63,5],[80,5]],
  [[0,1],[1,2],[1,3],[3,4],[3,5],[3,6],[6,7],[7,8],[8,9],[9,10],
   [9,11],[9,12],[12,13],[12,14],[14,15]]
] : JSON.parse(source.split('Arena '+fixture+'() {')[1].split('return ')[1].split(';')[0]
                    .replaceAll('{','[').replaceAll('}',']'));
const [gx,gy]=points.at(-1),tape=[compact ? [gx,gy-17,gx+9,gy+13] : [gx,gy-20,gx+40,gy+20]];
const links=points.map(()=>new Array(4).fill(-1));
const dist=points.map(()=>Infinity);
dist[0]=0;
const length=(a,b)=>Math.abs(points[a][0]-points[b][0])+Math.abs(points[a][1]-points[b][1]);
edges.forEach(([a,b])=>{
  const [[x0,y0],[x1,y1]]=[points[a],points[b]];
  tape.push([Math.min(x0,x1)-1.5,Math.min(y0,y1)-1.5,Math.max(x0,x1)+1.5,Math.max(y0,y1)+1.5]);
  const h=x0===x1 ? (y1<y0 ? 0 : 2) : (x1>x0 ? 1 : 3);
  links[a][h]=b; links[b][(h+2)%4]=a;
});
for (let n=0;n<points.length;n++) for(const [a,b] of edges) {
  dist[a]=Math.min(dist[a],dist[b]+length(a,b));
  dist[b]=Math.min(dist[b],dist[a]+length(a,b));
}
const nv=new EEPROMMemoryBackend(1024);
function readRoute() {
  assert.equal(nv.memory[64],0xd2,'No EEPROM route');
  const count=nv.memory[65];
  let node=0,h=3,cm=0,seq='';
  for(let i=0;i<=count;i++) {
    if(i>0) {
      const turn=nv.memory[66+((i-1)>>2)]>>((i-1)%4*2)&3;
      seq+='SRBL'[turn];h=(h+turn)%4;
    }
    const next=links[node][h];
    assert(next>=0,'Stored turn leaves the track at '+node+' ('+seq+')');
    cm+=length(node,next);node=next;
  }
  assert.equal(node,points.length-1,'Stored route misses finish');
  console.log('EEPROM',seq,'route',cm,'cm, reference',dist.at(-1),'cm');
  assert.equal(cm,fixture==='shortcut' && profile!=='explore' ? 250 : dist.at(-1));
}
function run(replay) {
  const board=boot(program,nv,profile);
  const {advance,press,enabled,red,adc,data}=board;
  advance(65);
  assert(!enabled());
  if(!replay) {
    for(let i=0;i<8;i++) adc.channelValues[i]=white[i]*5/1024;
    press();advance(90);
    for(let i=0;i<8;i++) adc.channelValues[i]=black[i]*5/1024;
    press();advance(270);
    assert.equal(nv.memory[0],0xc1,'Calibration was not saved');
    assert(!enabled());
  }
  let [x,y]=points[0],a=Math.PI,distance=0;
  if(compact) x+=6.6;
  let wasSpinning=false,dl=0,dr=0;
  if(process.env.STREAM) {assert(board.serial.writeByte(116));advance(40);}
  function sensors() {
    let c=Math.cos(a),s=Math.sin(a);
    for(let i=0;i<8;i++) {
      // A7 is physically leftmost. ADC calibration remains in pin order.
      const lateral=(3.5-i)*1.18;
      const px=x+c*6.6-s*lateral,py=y+s*6.6+c*lateral;
      let inside=-1;
      for(let j=0;j<tape.length;j++) {
        const t=tape[j];
        inside=Math.max(inside,Math.min(px-t[0],t[2]-px,py-t[1],t[3]-py));
      }
      const whiteFraction=Math.max(0,Math.min(1,0.5+inside/0.30));
      adc.channelValues[i]=Math.floor(black[i]-(black[i]-white[i])*whiteFraction)*5/1024;
    }
  }
  sensors();press();
  let began=false, time=0, firstRed=null, haltAt=0;
  for(;time<125000;time++) {
    if(enabled()) {
      haltAt=0;
      const pb=data[0x25],pd=data[0x2b],tcr=data[0x44];
      const lp=(tcr&32)?data[0x48]:(pd&32)?255:0;
      const rp=(tcr&128)?data[0x47]:(pd&64)?255:0;
      dl+=response*(Number(left)*lp*((pd>>7)-(pb&1))/4200-dl);
      dr+=response*(Number(right)*rp*(((pb>>1)&1)-((pb>>2)&1))/4200-dr);
      const spinning=dl*dr<0;
      if(process.env.TRACE && spinning!==wasSpinning)
        console.log(time,spinning?'pivot':'drive',x.toFixed(1),y.toFixed(1),
                    Math.round(a*180/Math.PI),board.log.trim().split('\n').at(-1));
      wasSpinning=spinning;
      if(!began) {
        assert(dl>0 && dr>0 && lp===120 && rp===120,'Expected both wheels forward at launch PWM 120');
        began=true;
      }
      const ds=(dl+dr)/2, yaw=(dl-dr)/11.2;
      x+=ds*Math.cos(a+yaw/2);y+=ds*Math.sin(a+yaw/2);a+=yaw;
      distance+=Math.abs(ds);
      sensors();
    } else if(began) {
      if(!haltAt) haltAt=time;
      if(time-haltAt>550 && (/Untouched RAM bytes: \d+\r?\n/.test(board.log) || time-haltAt>2400)) break;
    } else if(time>1000) break;
    advance(1);
    if(firstRed===null && red()) firstRed=time;
    if(time>0 && time%20000===0) console.log('t',time,'ms, position cm',x.toFixed(2),y.toFixed(2),board.log.trim().split('\n').at(-1));
  }
  const {log,minSP}=board;
  console.log(replay?'REPLAY':'DRY',fixture,left,right,profile,'elapsed from button release',haltAt||time,'ms, first LED',firstRed,'ms, distance',distance.toFixed(1),'cm, axle',x.toFixed(2),y.toFixed(2),'min sampled SP',minSP);
  if(process.env.STREAM) assert.match(log,/@[3456],\d+,-?\d+,-?\d+,-?\d+,\d+/);
  console.log(log.split(/\r?\n/).filter(l=>!l.startsWith('@') && (!l.startsWith('J cm=') || process.env.TRACE)).join(' | '));
  if(!red()||enabled()) console.log(log.slice(-450));
  assert(began && red() && !enabled() && haltAt>0,'Did not stop with finish LED on');
  assert(replay ? log.includes('Replay ms') : log.includes('Dry attempt ms'),'Unexpected mode or incomplete finish');
  const headroom=log.match(/Untouched RAM bytes: (\d+)/);
  assert(headroom && Number(headroom[1])>=150,'Low Nano stack headroom');
  if(compact) {
    // A 9 cm box cannot contain a 14.1 cm deck. Check axle and optical bar.
    for(const f of [0,6.6]) {
      const cx=x+f*Math.cos(a),cy=y+f*Math.sin(a);
      assert(cx>=gx && cx<=gx+9 && Math.abs(cy-gy)<3,'Missed practice goal');
    }
    assert(!/Map resynchronised/.test(log),'Lost map on the compact board');
    if(!replay) {
      assert.match(log,/Mapped route/);
      const js=Array.from(log.matchAll(/J cm=(\d+) exits=(\d+) move=(\d+)/g));
      assert.deepEqual(js.slice(0,4).map(m=>m.slice(2)),[['9','3'],['0','2'],['10','3'],['11','3']],
                   'Expected first T, dead end, return T and first cross');
      assert.equal(js.length,16,'Unexpected extra junctions');
    }
  } else for(const f of [-6.7,7.4]) for(const l of [-6.15,6.15]) {
    const cx=x+f*Math.cos(a)-l*Math.sin(a),cy=y+f*Math.sin(a)+l*Math.cos(a);
    assert(cx>=gx&&cx<=gx+40&&Math.abs(cy-gy)<=20,'Deck left the finish square');
  }
  if(!replay) {
    assert(haltAt<=120000,'Practice target exceeded');
    if(profile==='explore' && fixture==='shortcut') assert(firstRed<haltAt/2,'First box was not signalled');
  } else assert(haltAt<=150000,'Replay limit exceeded');
}
run(false);readRoute();run(true);
