// Dependency-free logic tests. These don't test browser layout or physical Wi-Fi.
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {execFileSync} = require('node:child_process');
const vm = require('node:vm');
const html = readFileSync(__dirname+'/../lfrDashboard.html','utf8');
const script = html.split('<script>')[1].split('</script>')[0];
const noop=()=>{};
const drawing=new Proxy({}, {get:()=>noop});
function element() {
  return {
    style:{}, classList:{toggle:noop,add:noop}, children:[], attrs:{},
    setAttribute(k,v){this.attrs[k]=v;}, toggleAttribute:noop,
    clientWidth:500,clientHeight:160,getContext:()=>drawing,reportValidity:()=>true,
    get valueAsNumber(){return Number(this.value);}, close:noop,
    set innerHTML(text) {
      const cells = (text.match(/class="cell"|<g transform=/g)||[]).length;
      this.children=Array.from({length:cells},()=>({...element(),children:[element(),element(),element()]}));
    }
  };
}
const ui={};
for (const match of html.split('<script>')[0].matchAll(/ id="([^"]+)"/g)) {
  assert(!ui[match[1]],'Duplicate HTML id '+match[1]);
  ui[match[1]]=element();
}
let time=100, ws, retry;
class MockSocket {
  static OPEN=1;
  constructor(url) {this.url=url; ws=this; this.readyState=1; this.sent=[];}
  message(data) {this.onmessage({data});}
  send(value) {this.sent.push(value);}
  close() {this.readyState=3; this.onclose();}
}
const context=vm.createContext({
  document:{getElementById:id=>{assert(ui[id],id);return ui[id];}},
  matchMedia:()=>({matches:false}), ResizeObserver:class {observe(){}},
  getComputedStyle:()=>({getPropertyValue:()=> 'monospace'}),
  performance:{now:()=>time},window:{devicePixelRatio:2},requestAnimationFrame:noop,
  setTimeout(fn,ms){if(ms===2000)retry=fn;},clearTimeout:noop,WebSocket:MockSocket
});
const run=code=>vm.runInContext(code,context);
run(script);
const dispatch={preventDefault:noop};
assert.equal(ui.status.textContent,'Demo mode');
assert.equal(ui.bits.textContent,'00001000');
assert.equal(ui.action.textContent,'Turning right');
assert.equal(ui.array.children.length,8);
ui.play.onclick();
ui.seek.value=0;
ui.seek.oninput();
assert.equal(ui.action.textContent,'Straight ahead');
ui.motorTab.onclick();
run('drawChart()');
assert.equal(ui.motorTab.attrs['aria-pressed'],'true');
ui.speed.value=0;
ui.tune.onsubmit(dispatch);
assert.equal(ui.action.textContent,'Stopped');
ui.reset.onclick();
ui.tune.onsubmit(dispatch);
assert.equal(ui.action.textContent,'Straight ahead');

// Use the firmware itself as an independent reference for the demo.
const masks=run('events.flatMap(([duration,mask])=>Array(duration/5).fill(mask))');
for (const settings of [[35.96,.21,9.074,80],[12,0,5,105],[0,0,0,0],[100,100,100,255]]) {
  const samples=run('simulate('+JSON.stringify(settings)+')');
  const trace=execFileSync(process.argv[2],[],{encoding:'utf8',input:settings.concat(masks).join(' ')});
  const rows=trace.trim().split('\n');
  assert.equal(rows.length,samples.length);
  rows.forEach((row,i)=>{
    const [error,l,r,mode]=row.split(' ').map(Number);
    const f=samples[i];
    assert.equal(f.mode,run('modes['+mode+']'));
    assert.equal(f.error,error);
    // Single precision on the Uno vs double precision in JS near rounding boundaries.
    assert(Math.abs(l-f.left)<=1 && Math.abs(r-f.right)<=1, 'PWM mismatch at '+f.t);
  });
}
for (const bad of ['','0,,1,1,2','1,0,0,0,0,6,TRACK','0,32,1,1,2,5,TRACK',
  '0,256,0,0,0','0,1,256,1,2','CFG,1000,0,0,80','Infinity,1,1,1,2',
  '1,8,-128,2,20,8,INVALID','0,18,90,1,4,5e0,TRACK','0,1,1,2,3,8,TRACK\n0,1']) {
  assert.equal(run('parseLine('+JSON.stringify(bad)+')'),null);
}
ui.host.value='192.168.4.1';
ui.link.onsubmit(dispatch);
assert.equal(ws.url,'ws://192.168.4.1/ws');
ws.onopen();
assert.equal(ui.apply.disabled,true);
ws.message('0.00,4,105,105,105,5,TRACK');
assert.equal(ui.array.children.length,5);
assert.equal(ui.apply.disabled,true);
ws.message('CFG,35.960,0.210,9.074,105');
assert.equal(ui.speed.value,105);
assert.equal(ui.apply.disabled,false);
ui.kp.value=25;
ui.tune.oninput();
ws.message('CFG,35.960,0.210,9.074,105');
assert.equal(ui.kp.value,25);
ui.tune.onsubmit(dispatch);
assert.deepEqual(ws.sent,['P25.000,I0.210,D9.074,S105\n']);
assert.equal(ui.apply.disabled,true);
ws.message('CFG,25.000,0.210,9.074,105');
assert.match(ui.help.textContent,/confirmed/);
ws.message('-3,16,-45,255,105,5,TRACK');
assert.equal(ui.action.textContent,'Pivoting left');
ui.play.onclick();
for(let i=0;i<650;i++){
  time+=50;
  ws.message('0,4,105,105,105,5,TRACK');
}
assert.equal(run('samples.length'),600);
assert.equal(ui.action.textContent,'Pivoting left');
assert.equal(ui.apply.disabled,true);
ui.jump.onclick();
assert.equal(ui.action.textContent,'Straight ahead');
time+=1100;
ws.message('malformed');
run('animate(performance.now())');
assert.equal(ui.action.textContent,'Signal lost');
assert.equal(ui.apply.disabled,true);
ws.message('0,4,105,105,105,5,TRACK');
assert.equal(ui.status.textContent,'Live robot');
ws.close();
assert.equal(ui.apply.disabled,true);
retry();
ws.onopen();
ws.message('0.00,24,80,80,80\r');
assert.equal(ui.bits.textContent,'00011000');
assert.equal(ui.array.children.length,8);
assert.match(ui.help.textContent,/Legacy/);
ws.message('0,255,0,0,80,8,FINISH');
assert.equal(ui.action.textContent,'Stopped');
assert.equal(ui.apply.disabled,true);
ui.connect.onclick();
assert.equal(ui.status.textContent,'Demo mode');
console.log('Dashboard: demo/firmware replay, parsing, controls, readback, stale link and reconnect passed');
