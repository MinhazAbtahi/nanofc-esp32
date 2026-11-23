// Dashboard HTML served at "/". Self-contained (inline CSS/JS), responsive.
// Talks to the same HTTP API as the stock firmware's dashboard:
// /telemetry (poll), /params, /param, /cmd, /control, /update.
#pragma once

namespace fc {

const char DASHBOARD_HTML[] PROGMEM = R"HTML(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>NanoFC-ESP32</title>
<style>
:root{--bg:#0d1117;--card:#161b22;--fg:#e6edf3;--dim:#8b949e;--ok:#3fb950;--warn:#d29922;--bad:#f85149;--acc:#58a6ff}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.4 system-ui,sans-serif}
.wrap{max-width:960px;margin:0 auto;padding:12px}
h1{font-size:clamp(1.2rem,4vw,1.6rem);margin:8px 0}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px}
.card{background:var(--card);border-radius:10px;padding:10px}
.card h3{margin:0 0 6px;font-size:.8rem;color:var(--dim);text-transform:uppercase;letter-spacing:.05em}
.big{font-size:clamp(1.3rem,4vw,2rem);font-weight:700}
.ok{color:var(--ok)}.warn{color:var(--warn)}.bad{color:var(--bad)}.dim{color:var(--dim)}
.horizon{width:110px;height:110px;border-radius:50%;overflow:hidden;position:relative;background:var(--acc);margin:auto}
.horizon .gnd{position:absolute;left:-60px;right:-60px;height:200%;top:50%;background:#5a3a12;transform-origin:top center}
.horizon .mark{position:absolute;top:0;bottom:0;left:50%;width:2px;background:var(--fg);z-index:2}
.bars{display:flex;gap:6px;align-items:flex-end;height:64px}
.bars div{flex:1;background:var(--acc);min-height:2px;border-radius:3px 3px 0 0;position:relative}
.bars span{position:absolute;bottom:-18px;left:0;right:0;text-align:center;color:var(--dim);font-size:.7rem}
.row{display:flex;gap:8px;flex-wrap:wrap;margin:10px 0}
button{background:#21262d;color:var(--fg);border:1px solid #30363d;border-radius:8px;padding:8px 14px;font:inherit;cursor:pointer}
button.arm{border-color:var(--ok);color:var(--ok)} button.dis{border-color:var(--bad);color:var(--bad)}
button.on{background:var(--acc);color:#000}
input[type=text]{background:#0d1117;color:var(--fg);border:1px solid #30363d;border-radius:6px;padding:6px;width:90px;font:inherit}
input[type=range]{width:100%}
label.vr{display:block;color:var(--dim);font-size:.8rem}
table{width:100%;border-collapse:collapse;font-size:.8rem}
td,th{padding:4px 6px;border-bottom:1px solid #21262d;text-align:left}
.scroll{overflow-x:auto}
#toast{position:fixed;left:50%;bottom:16px;transform:translateX(-50%);background:#21262d;border:1px solid #30363d;padding:8px 14px;border-radius:8px;display:none;z-index:9}
@media(max-width:640px){.horizon{width:90px;height:90px}}
</style>
</head>
<body>
<div class="wrap">
<h1>NanoFC-ESP32 <span id="st" class="dim"></span></h1>
<div class="grid">
  <div class="card"><h3>Attitude</h3>
    <div class="horizon"><div class="gnd" id="hz"></div><div class="mark"></div></div>
    <div style="text-align:center" class="dim"><span id="rp">0.0 / 0.0</span> deg</div>
    <div style="text-align:center" class="dim"><span id="yaw">0.0</span> deg</div>
  </div>
  <div class="card"><h3>Status</h3>
    <div>Mode <b id="mode">STAB</b></div>
    <div id="armed">disarmed</div>
    <div id="landed" class="dim"></div>
    <div class="dim" id="fs"></div>
  </div>
  <div class="card"><h3>Battery</h3><div class="big" id="v">--</div><div class="dim">volts</div></div>
  <div class="card"><h3>Loop</h3><div class="big" id="lr">--</div><div class="dim" id="jit"></div></div>
  <div class="card"><h3>Baro</h3><div>AGL <b id="agl">--</b> m</div><div>vz <b id="vz">--</b> m/s</div><div class="dim">conf <span id="conf">--</span></div></div>
</div>
<div class="grid" style="margin-top:10px">
  <div class="card"><h3>Motors</h3><div class="bars"><div id="m0"><span>0 RL</span></div><div id="m1"><span>1 RR</span></div><div id="m2"><span>2 FR</span></div><div id="m3"><span>3 FL</span></div></div></div>
  <div class="card"><h3>Commands</h3>
    <div class="row" style="margin:0">
      <button class="arm" onclick="cmd('arm')">ARM</button>
      <button class="dis" onclick="cmd('disarm')">DISARM</button>
      <button onclick="cmd('calgyro')">CAL GYRO</button>
      <button onclick="cmd('althold')">ALT HOLD</button>
    </div>
    <div class="row" style="margin:0">
      <button data-mode="RAW" onclick="setMode(this)">RAW</button>
      <button data-mode="ACRO" onclick="setMode(this)">ACRO</button>
      <button data-mode="STAB" onclick="setMode(this)">STAB</button>
      <button data-mode="AUTO" onclick="setMode(this)">AUTO</button>
    </div>
  </div>
</div>
<div class="card" style="margin-top:10px">
  <h3>Virtual sticks <label style="text-transform:none"><input type="checkbox" id="ven" onchange="this.checked&&confirm('Careful: these really move the vehicle. Props off until verified.')"> enable</label></h3>
  <label class="vr">thrust <span id="tvt">0.00</span></label><input type="range" id="thr" min="0" max="1" step="0.01" value="0">
  <label class="vr">roll <span id="tvr">0</span></label><input type="range" id="rol" min="-30" max="30" step="1" value="0">
  <label class="vr">pitch <span id="tvp">0</span></label><input type="range" id="pit" min="-30" max="30" step="1" value="0">
  <label class="vr">yaw rate <span id="tvy">0</span></label><input type="range" id="yv" min="-120" max="120" step="1" value="0">
</div>
<div class="card" style="margin-top:10px">
  <h3>Parameters</h3>
  <input type="text" id="pf" placeholder="filter (name)" style="width:180px" oninput="renderParams()">
  <div class="scroll" style="max-height:300px;overflow-y:auto;margin-top:8px"><table id="pt"></table></div>
</div>
<div class="card" style="margin-top:10px">
  <h3>OTA update</h3>
  <input type="file" id="fw" accept=".bin,.ota">
  <button onclick="ota()">Upload firmware</button>
  <span id="otast" class="dim"></span>
</div>
<p class="dim">0=RL 1=RR 2=FR 3=FL &middot; REST API: /telemetry /params /param /cmd /control /update</p>
</div>
<div id="toast"></div>
<script>
let T=null, params=[], lastCtl=0;
const $=id=>document.getElementById(id);
function toast(s){const t=$('toast');t.textContent=s;t.style.display='block';setTimeout(()=>t.style.display='none',2500)}
async function cmd(c){const r=await fetch('/cmd',{method:'POST',body:JSON.stringify({cmd:c})});const j=await r.json();toast(c+': '+(j.ok?'ok':(j.error||'failed')));
  if(c==='arm'&&j.ok)setTimeout(async()=>{try{const t=await(await fetch('/telemetry')).json();if(!t.armed)toast('arm refused: '+((t.state&&t.state.armRefusal)||'unknown'))}catch(e){}},300)}
async function setMode(b){const r=await fetch('/control',{method:'POST',body:JSON.stringify({mode:b.dataset.mode})});const j=await r.json();if(!j.ok)toast(j.error||'failed')}
async function pollTelemetry(){
  try{
    const r=await fetch('/telemetry');T=await r.json();
    const roll=T.roll||0,pitch=T.pitch||0,yaw=T.yaw||0;
    $('hz').style.transform='rotate('+(-roll)+'deg) translateX('+(pitch*2)+'px) translateY('+(pitch*0)+'px)';
    $('hz').style.top='calc(50% + '+(pitch*1.6)+'px)';
    $('rp').textContent=roll.toFixed(1)+' / '+pitch.toFixed(1);
    $('yaw').textContent=yaw.toFixed(1);
    $('mode').textContent=T.mode;const a=$('armed');
    a.textContent=T.armed?'ARMED':'disarmed';a.className=T.armed?'bad':'ok';
    $('landed').textContent=T.landed?'landed':'flying';
    const fs=T.state&&T.state.failsafeFlags||0;
    $('fs').textContent=fs?('FAILSAFE flags: '+fs):'';
    $('fs').className=fs?'bad':'dim';
    $('st').textContent=T.landed?'':' [in flight]';
    $('v').textContent=(T.voltage||0).toFixed(2);
    $('lr').textContent=(T.loopRate||0).toFixed(0)+' Hz';
    $('jit').textContent='jitter '+(T.state&&T.state.jitterUs||0).toFixed(0)+' us';
    $('agl').textContent=(T.baro&&T.baro.agl!=null?T.baro.agl:0).toFixed(2);
    $('vz').textContent=(T.baro&&T.baro.vz!=null?T.baro.vz:0).toFixed(2);
    $('conf').textContent=(T.baro&&T.baro.conf!=null?T.baro.conf:0).toFixed(2);
    for(let i=0;i<4;i++){const el=$('m'+i);const v=(T.motors&&T.motors[i]||0)*100;el.style.height=Math.max(2,v)+'%';}
    document.querySelectorAll('[data-mode]').forEach(b=>b.classList.toggle('on',b.dataset.mode===T.mode));
  }catch(e){}
}
async function pollParams(){
  try{const r=await fetch('/params');params=(await r.json()).params;renderParams()}catch(e){}
}
function renderParams(){
  const f=($('pf').value||'').toUpperCase();
  let h='<tr><th>name</th><th>value</th><th>range</th><th></th></tr>';
  for(const p of params){
    if(f&&!p.name.includes(f))continue;
    const isStr=p.type==='str';
    h+='<tr><td title="'+p.desc+'">'+p.name+'</td><td><input type="text" id="pv_'+p.name+'" value="'+p.value+'"></td>'+
       '<td class="dim">'+p.min+'..'+p.max+'</td>'+
       '<td><button onclick="setP(\''+p.name+'\')">set</button></td></tr>';
  }
  $('pt').innerHTML=h;
}
async function setP(n){
  const v=$('pv_'+n).value;
  const r=await fetch('/param',{method:'POST',body:JSON.stringify({name:n,value:v})});
  const j=await r.json();toast(n+': '+(j.ok?'ok':(j.error||'failed')));pollParams();
}
async function sendCtl(){
  if(!$('ven').checked)return;
  const b={thrust:+$('thr').value,roll:+$('rol').value,pitch:+$('pit').value,yaw:+$('yv').value};
  $('tvt').textContent=b.thrust.toFixed(2);$('tvr').textContent=b.roll;$('tvp').textContent=b.pitch;$('tvy').textContent=b.yaw;
  await fetch('/control',{method:'POST',body:JSON.stringify(b)});
}
async function ota(){
  const f=$('fw').files[0];if(!f)return toast('pick a .bin first');
  if(T&&T.armed)return toast('disarm before OTA');
  $('otast').textContent='uploading...';
  const r=await fetch('/update',{method:'POST',body:f});
  $('otast').textContent=r.ok?'done, rebooting':'rejected ('+r.status+')';
}
setInterval(pollTelemetry,70);
setInterval(sendCtl,100);
pollParams();pollTelemetry();
</script>
</body>
</html>)HTML";

}  // namespace fc
