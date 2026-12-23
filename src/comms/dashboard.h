// Dashboard HTML served at "/". Self-contained (inline CSS/JS), responsive.
// Tabs: Overview (telemetry, commands, desktop sliders), Fly (full-screen
// touch controller for phones, dual virtual sticks + gamepad), Tune (relay
// auto-tuner front end), Params, Firmware.
// Transport: WebSocket on port 81 (sticks at 50 Hz, telemetry pushed at
// 20 Hz) with automatic fallback to the HTTP API:
// /telemetry, /params, /param, /cmd, /control, /update.
#pragma once

namespace fc {

const char DASHBOARD_HTML[] PROGMEM = R"HTML(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="theme-color" content="#0d1117">
<title>NanoFC-ESP32</title>
<style>
:root{--bg:#0d1117;--card:#161b22;--fg:#e6edf3;--dim:#8b949e;--ok:#3fb950;--warn:#d29922;--bad:#f85149;--acc:#58a6ff;--line:#30363d}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.4 system-ui,sans-serif}
.wrap{max-width:980px;margin:0 auto;padding:12px 12px 70px}
header{display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin:4px 0 10px}
h1{font-size:clamp(1.1rem,4vw,1.5rem);margin:0;flex:1}
.chip{border:1px solid var(--line);border-radius:999px;padding:2px 10px;font-size:.8rem;white-space:nowrap}
nav{position:fixed;left:0;right:0;bottom:0;display:flex;background:var(--card);border-top:1px solid var(--line);z-index:5}
nav button{flex:1;border:0;border-radius:0;background:none;padding:12px 4px;color:var(--dim)}
nav button.on{color:var(--acc);background:#1c2330}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px}
.card{background:var(--card);border-radius:10px;padding:10px;margin-top:10px}
.grid .card{margin-top:0}
.card h3{margin:0 0 6px;font-size:.8rem;color:var(--dim);text-transform:uppercase;letter-spacing:.05em}
.big{font-size:clamp(1.3rem,4vw,2rem);font-weight:700}
.ok{color:var(--ok)}.warn{color:var(--warn)}.bad{color:var(--bad)}.dim{color:var(--dim)}
.horizon{width:110px;height:110px;border-radius:50%;overflow:hidden;position:relative;background:var(--acc);margin:auto}
.horizon .gnd{position:absolute;left:-60px;right:-60px;height:200%;top:50%;background:#5a3a12;transform-origin:top center}
.horizon .mark{position:absolute;top:50%;left:20%;right:20%;height:2px;background:#fff;z-index:2}
.bars{display:flex;gap:6px;align-items:flex-end;height:64px;margin-bottom:18px}
.bars div{flex:1;background:var(--acc);min-height:2px;border-radius:3px 3px 0 0;position:relative}
.bars span{position:absolute;bottom:-18px;left:0;right:0;text-align:center;color:var(--dim);font-size:.7rem}
.row{display:flex;gap:8px;flex-wrap:wrap;margin:6px 0}
button{background:#21262d;color:var(--fg);border:1px solid var(--line);border-radius:8px;padding:8px 14px;font:inherit;cursor:pointer;user-select:none}
button.arm{border-color:var(--ok);color:var(--ok)} button.dis{border-color:var(--bad);color:var(--bad)}
button.on{background:var(--acc);color:#000}
button:disabled{opacity:.4}
input[type=text],input[type=number]{background:#0d1117;color:var(--fg);border:1px solid var(--line);border-radius:6px;padding:6px;width:90px;font:inherit}
input[type=range]{width:100%}
label.vr{display:block;color:var(--dim);font-size:.8rem}
table{width:100%;border-collapse:collapse;font-size:.8rem}
td,th{padding:4px 6px;border-bottom:1px solid #21262d;text-align:left}
.scroll{overflow-x:auto}
.tab{display:none}.tab.on{display:block}
#toast{position:fixed;left:50%;bottom:64px;transform:translateX(-50%);background:#21262d;border:1px solid var(--line);padding:8px 14px;border-radius:8px;display:none;z-index:30;max-width:90vw;text-align:center}
/* ---- Fly (full-screen touch controller) ---- */
#fly{position:fixed;inset:0;background:#05080c;display:none;flex-direction:column;z-index:20;touch-action:none;user-select:none;-webkit-user-select:none;overscroll-behavior:none}
#fly.on{display:flex}
body.flying{overflow:hidden}
.hud{display:flex;align-items:center;gap:6px;padding:6px 8px;padding-top:max(6px,env(safe-area-inset-top));flex-wrap:wrap;font-size:.85rem}
.hud .chip{background:#0d1117}
.hud .sp{flex:1}
#warn{min-height:1.5em;text-align:center;font-weight:700;font-size:1rem;padding:0 8px}
.pad{flex:1;display:grid;grid-template-columns:1fr auto 1fr;align-items:center;gap:8px;padding:6px 10px max(10px,env(safe-area-inset-bottom))}
.stick{position:relative;width:min(42vw,62vh,300px);aspect-ratio:1;border-radius:22%;background:radial-gradient(circle,#1c2330 0,#11161d 70%);border:2px solid #263040;justify-self:center;touch-action:none}
.stick::before,.stick::after{content:"";position:absolute;background:#263040}
.stick::before{left:50%;top:8%;bottom:8%;width:2px;margin-left:-1px}
.stick::after{top:50%;left:8%;right:8%;height:2px;margin-top:-1px}
.knob{position:absolute;left:50%;top:50%;width:28%;height:28%;margin:-14% 0 0 -14%;border-radius:50%;background:var(--acc);opacity:.9;box-shadow:0 0 12px #58a6ff88;z-index:2;pointer-events:none}
.stick.thr .knob{background:var(--warn);box-shadow:0 0 12px #d2992288}
.stick .lbl{position:absolute;top:4px;left:0;right:0;text-align:center;font-size:.7rem;color:var(--dim);pointer-events:none}
.mid{display:flex;flex-direction:column;align-items:center;gap:8px;min-width:110px}
.mid .horizon{width:min(18vw,26vh,120px);height:min(18vw,26vh,120px)}
.mid button{width:100%;padding:10px 8px}
#armBtn{position:relative;overflow:hidden;font-weight:700}
#armBtn i{position:absolute;left:0;top:0;bottom:0;width:0;background:#3fb95055}
#killBtn{background:#3a1012;border-color:var(--bad);color:#fff;font-weight:800;font-size:1.05rem;padding:14px 8px}
.modes{display:flex;gap:4px;width:100%}
.modes button{padding:8px 0;font-size:.8rem}
#flyCfg{position:absolute;inset:10% 8%;background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px;display:none;overflow:auto;z-index:25}
#flyCfg.on{display:block}
#flyCfg label{display:flex;justify-content:space-between;align-items:center;gap:8px;margin:6px 0}
@media (orientation:portrait){.pad{grid-template-columns:1fr 1fr;grid-template-rows:auto 1fr;align-items:end}.mid{grid-column:1/3;grid-row:1;flex-direction:row;flex-wrap:wrap;justify-content:center}#sL{grid-row:2;grid-column:1}#sR{grid-row:2;grid-column:2}.mid button{width:auto}.mid .horizon{display:none}.modes{width:auto}}
</style>
</head>
<body>
<div class="wrap">
<header>
  <h1>NanoFC-ESP32</h1>
  <span class="chip" id="cConn">connecting…</span>
  <span class="chip" id="cArm">disarmed</span>
  <span class="chip" id="cBat">-- V</span>
</header>

<section class="tab on" id="t-ov">
<div class="grid">
  <div class="card"><h3>Attitude</h3>
    <div class="horizon"><div class="gnd" id="hz"></div><div class="mark"></div></div>
    <div style="text-align:center" class="dim"><span id="rp">0.0 / 0.0</span> deg</div>
    <div style="text-align:center" class="dim">yaw <span id="yaw">0.0</span> deg</div>
  </div>
  <div class="card"><h3>Status</h3>
    <div>Mode <b id="mode">STAB</b></div>
    <div id="armed">disarmed</div>
    <div id="landed" class="dim"></div>
    <div id="fs" class="dim"></div>
    <div class="dim">pilot: <span id="pilot">none</span></div>
  </div>
  <div class="card"><h3>Battery</h3><div class="big" id="v">--</div><div class="dim">volts</div></div>
  <div class="card"><h3>Loop</h3><div class="big" id="lr">--</div><div class="dim" id="jit"></div></div>
  <div class="card"><h3>Baro</h3><div>AGL <b id="agl">--</b> m</div><div>vz <b id="vz">--</b> m/s</div><div class="dim">conf <span id="conf">--</span></div></div>
</div>
<div class="grid" style="margin-top:10px">
  <div class="card"><h3>Motors</h3><div class="bars"><div id="m0"><span>0 RL</span></div><div id="m1"><span>1 RR</span></div><div id="m2"><span>2 FR</span></div><div id="m3"><span>3 FL</span></div></div></div>
  <div class="card"><h3>Commands</h3>
    <div class="row">
      <button class="arm" onclick="armReq()">ARM</button>
      <button class="dis" onclick="kill()">DISARM</button>
      <button onclick="cmd('calgyro')">CAL GYRO</button>
      <button onclick="cmd('althold')">ALT HOLD</button>
      <button onclick="cmd('armreset')">CLEAR CRASH</button>
    </div>
    <div class="row">
      <button data-mode="RAW" onclick="setMode('RAW')">RAW</button>
      <button data-mode="ACRO" onclick="setMode('ACRO')">ACRO</button>
      <button data-mode="STAB" onclick="setMode('STAB')">STAB</button>
      <button data-mode="AUTO" onclick="setMode('AUTO')">AUTO</button>
    </div>
    <button style="width:100%;margin-top:4px" onclick="openFly()">&#9992; Open touch controller</button>
  </div>
</div>
<div class="card">
  <h3>Desktop sliders <label style="text-transform:none"><input type="checkbox" id="ven" onchange="venChange(this)"> enable</label></h3>
  <label class="vr">thrust <span id="tvt">0.00</span></label><input type="range" id="thr" min="0" max="1" step="0.01" value="0">
  <label class="vr">roll <span id="tvr">0</span></label><input type="range" id="rol" min="-30" max="30" step="1" value="0">
  <label class="vr">pitch <span id="tvp">0</span></label><input type="range" id="pit" min="-30" max="30" step="1" value="0">
  <label class="vr">yaw rate <span id="tvy">0</span></label><input type="range" id="yv" min="-120" max="120" step="1" value="0">
</div>
<p class="dim">0=RL 1=RR 2=FR 3=FL &middot; link: WebSocket :81, UDP :4210 &middot; REST: /telemetry /params /param /cmd /control /update</p>
</section>

<section class="tab" id="t-tu">
<div class="card">
  <h3>Rate-loop auto-tune <label style="text-transform:none"><input type="checkbox" id="ten" onchange="tenChange(this)"> enable</label></h3>
  <p class="dim">The relay runs <b>on the drone</b> at the flight-loop rate (this page only starts it and reads the result), so Wi-Fi latency does not skew the numbers.
    Needs props on, a tether or a very safe hover, STAB or ACRO mode, and thrust above 20 %. It stops by itself on 35&deg; tilt, link loss, disarm or 12 s.</p>
  <label class="vr">thrust <span id="tthv">0.00</span> (this page is the pilot while the tab is open and enabled)</label>
  <input type="range" id="tthr" min="0" max="1" step="0.01" value="0">
  <div class="row">
    <button class="arm" onclick="armReq()">ARM</button>
    <button class="dis" onclick="kill()">DISARM</button>
    <button data-mode="STAB" onclick="setMode('STAB')">STAB</button>
    <button data-mode="ACRO" onclick="setMode('ACRO')">ACRO</button>
  </div>
  <div class="row">
    <label>axis <select id="tax"><option value="0">roll</option><option value="1">pitch</option><option value="2">yaw</option></select></label>
    <label>amplitude <input type="number" id="tamp" value="0.06" min="0.01" max="0.25" step="0.01"></label>
    <button id="tgo" onclick="tuneGo()">START</button>
    <button class="dis" onclick="tuneStop()">STOP</button>
  </div>
  <div id="tst" class="dim">idle</div>
  <div class="scroll"><table id="tres"></table></div>
  <div class="row">
    <label>apply scale <input type="number" id="tscl" value="0.8" min="0.3" max="1.2" step="0.05"></label>
    <button id="tapply" onclick="tuneApply()" disabled>APPLY GAINS</button>
  </div>
  <p class="dim">Gains are Tyreus-Luyben (conservative). Roll/pitch set PID_RP_P/I/D; yaw sets PID_Y_P/I (yaw D untouched).
    Lower the scale if the first hover feels twitchy; re-run after a prop or battery change. Applied values are live and saved with the other parameters.</p>
</div>
</section>

<section class="tab" id="t-pa">
<div class="card">
  <h3>Parameters</h3>
  <input type="text" id="pf" placeholder="filter (name)" style="width:180px" oninput="renderParams()">
  <button onclick="pollParams()">reload</button>
  <div class="scroll" style="max-height:65vh;overflow-y:auto;margin-top:8px"><table id="pt"></table></div>
</div>
</section>

<section class="tab" id="t-fw">
<div class="card">
  <h3>OTA update</h3>
  <p class="dim">Rejected while armed or motors are spinning. After an update, arming stays locked for 30 s.</p>
  <input type="file" id="fw" accept=".bin,.ota">
  <button onclick="ota()">Upload firmware</button>
  <span id="otast" class="dim"></span>
</div>
<div class="card"><h3>Device</h3><div class="dim" id="dev">--</div>
  <div class="row"><button onclick="if(confirm('Reboot the flight controller?'))cmd('reboot')">Reboot</button></div></div>
</section>
</div>

<nav>
  <button class="on" data-t="t-ov" onclick="tab(this)">Overview</button>
  <button onclick="openFly()">Fly</button>
  <button data-t="t-tu" onclick="tab(this)">Tune</button>
  <button data-t="t-pa" onclick="tab(this)">Params</button>
  <button data-t="t-fw" onclick="tab(this)">Firmware</button>
</nav>

<div id="fly">
  <div class="hud">
    <button onclick="closeFly()" style="padding:4px 10px">&#10005;</button>
    <span class="chip" id="fConn">--</span>
    <span class="chip" id="fArm">disarmed</span>
    <span class="chip" id="fMode">STAB</span>
    <span class="chip" id="fBat">-- V</span>
    <span class="chip" id="fAlt">alt --</span>
    <span class="chip" id="fThr">thr 0%</span>
    <span class="sp"></span>
    <button onclick="fullscreen()" style="padding:4px 10px">&#x26F6;</button>
    <button onclick="$('flyCfg').classList.toggle('on')" style="padding:4px 10px">&#9881;</button>
  </div>
  <div id="warn"></div>
  <div class="pad">
    <div class="stick thr" id="sL"><div class="knob"></div><div class="lbl">throttle / yaw</div></div>
    <div class="mid">
      <div class="horizon"><div class="gnd" id="fhz"></div><div class="mark"></div></div>
      <button id="armBtn"><i></i><span>HOLD TO ARM</span></button>
      <button id="killBtn" onclick="kill()">DISARM</button>
      <div class="modes">
        <button data-fm="STAB" onclick="setMode('STAB')">STAB</button>
        <button data-fm="ACRO" onclick="setMode('ACRO')">ACRO</button>
        <button id="fAh" onclick="toggleAlt()">ALT</button>
      </div>
    </div>
    <div class="stick" id="sR"><div class="knob"></div><div class="lbl">roll / pitch</div></div>
  </div>
  <div id="flyCfg">
    <h3 style="margin-top:0">Controller settings</h3>
    <label>Max angle (STAB/AUTO, deg) <input type="number" data-k="maxAng" min="5" max="45"></label>
    <label>Max rate (ACRO, deg/s) <input type="number" data-k="maxRate" min="30" max="720"></label>
    <label>Max yaw rate (deg/s) <input type="number" data-k="maxYaw" min="30" max="400"></label>
    <label>RAW torque scale (0-1) <input type="number" data-k="rawScale" min="0.05" max="1" step="0.05"></label>
    <label>Expo (0-1) <input type="number" data-k="expo" min="0" max="1" step="0.05"></label>
    <label>Throttle limit (0-1) <input type="number" data-k="thrMax" min="0.2" max="1" step="0.05"></label>
    <label>Haptic feedback <input type="checkbox" data-k="haptic"></label>
    <label>Gamepad (RT throttle, sticks, B = disarm) <input type="checkbox" data-k="gamepad"></label>
    <p class="dim">Releasing the right stick re-centres it; the throttle stays where you leave it.
      If this page is hidden or the link drops for 1 s, the drone levels off and descends for a few seconds (FS_DESC_S), then disarms. If the link returns first with the throttle still up, you get control back.</p>
    <button onclick="$('flyCfg').classList.remove('on')">Close</button>
  </div>
</div>
<div id="toast"></div>

<script>
const $=id=>document.getElementById(id);
let lastErr='',lastErrT=0;
let T=null,params=[],ws=null,wsOk=false,seq=0,pings={},rtt=null,amPilot=false,flyOn=false,lastArmed=false,lastFs=0,httpBusy=false;
const DEF={maxAng:25,maxRate:300,maxYaw:150,rawScale:0.3,expo:0.3,thrMax:1,haptic:true,gamepad:true};
let S=Object.assign({},DEF);try{Object.assign(S,JSON.parse(localStorage.getItem('nfcFly')||'{}'))}catch(e){}
function saveS(){try{localStorage.setItem('nfcFly',JSON.stringify(S))}catch(e){}}
function toast(s){const t=$('toast');t.textContent=s;t.style.display='block';clearTimeout(toast.h);toast.h=setTimeout(()=>t.style.display='none',2500)}
function buzz(p){if(S.haptic&&navigator.vibrate)try{navigator.vibrate(p)}catch(e){}}

/* ---------- transport: WebSocket first, HTTP fallback ---------- */
function wsConnect(){
  try{ws=new WebSocket('ws://'+(location.hostname||'192.168.4.1')+':81/')}catch(e){return setTimeout(wsConnect,1500)}
  ws.onopen=()=>{wsOk=true};
  ws.onclose=()=>{wsOk=false;amPilot=false;pings={};setTimeout(wsConnect,1000)};
  ws.onerror=()=>{try{ws.close()}catch(e){}};
  ws.onmessage=ev=>{let j;try{j=JSON.parse(ev.data)}catch(e){return}
    if(j.t==='pong'){const t0=pings[j.ping];if(t0){rtt=performance.now()-t0;delete pings[j.ping]}amPilot=!!j.pilot;return}
    if(j.t==='err'){const n=performance.now();   // sticks stream at 50 Hz: show each error once per 3 s
      if(j.error!==lastErr||n-lastErrT>3000){toast(j.error);lastErr=j.error;lastErrT=n}return}
    onTel(j)};
}
function wsSend(o){if(wsOk&&ws.readyState===1){ws.send(JSON.stringify(o));return true}return false}
async function http(path,o){try{const r=await fetch(path,{method:'POST',body:JSON.stringify(o)});const j=await r.json();if(!j.ok)toast(j.error||'failed');return j}catch(e){toast('no connection')}}
function send(o,path){if(!wsSend(o))return http(path||'/control',o)}
setInterval(()=>{if(wsOk){pings[++seq&0xffff]=performance.now();wsSend({ping:seq&0xffff})}},1000);
setInterval(async()=>{if(wsOk)return;try{onTel(await(await fetch('/telemetry')).json())}catch(e){}},120);

/* ---------- commands ---------- */
function cmd(c){send({cmd:c},'/cmd');toast(c)}
function setMode(m){send({mode:m})}
function kill(){const o={arm:false};if(!wsSend(o))http('/cmd',{cmd:'disarm'});buzz([60,40,60])}
function armReq(){
  const thr=flyOn?ctl().thrust:tuneOn()?(+$('tthr').value||0):(+$('thr').value||0);
  if(thr>0.04)return toast('lower throttle to arm');
  send({arm:true,thrust:0});
  setTimeout(()=>{if(T&&!T.armed)toast('arm refused: '+((T.state&&T.state.armRefusal)||'unknown'))},450);
}
function toggleAlt(){send({althold:!(T&&T.rc&&T.rc.althold)})}

/* ---------- telemetry ---------- */
const FS={1:'LINK LOST',2:'IMU FAULT',4:'BATTERY LOW',8:'BATTERY CRITICAL',16:'CRASH / TILT',32:'AUTO-DESCENT'};
function fsText(f){return Object.keys(FS).filter(k=>f&k).map(k=>FS[k]).join(' · ')}
function horizon(el,r,p){el.style.transform='rotate('+(-r)+'deg)';el.style.top='calc(50% + '+Math.max(-60,Math.min(60,p*1.6))+'px)'}
function onTel(j){
  T=j;const roll=T.roll||0,pitch=T.pitch||0,st=T.state||{},bar=T.baro||{},lk=T.link||{};
  const fs=st.failsafeFlags||0,armed=!!T.armed,volt=(T.voltage||0).toFixed(2)+' V';
  horizon($('hz'),roll,pitch);horizon($('fhz'),roll,pitch);
  $('rp').textContent=roll.toFixed(1)+' / '+pitch.toFixed(1);$('yaw').textContent=(T.yaw||0).toFixed(1);
  $('mode').textContent=T.mode;$('armed').textContent=armed?'ARMED':'disarmed';$('armed').className=armed?'bad':'ok';
  $('landed').textContent=T.landed?'landed':'flying';
  $('fs').textContent=fs?'FAILSAFE: '+fsText(fs):'';$('fs').className=fs?'bad':'dim';
  $('pilot').textContent=(lk.pilot||'none')+(lk.ws!=null?' · ws clients '+lk.ws:'')+(lk.udp?' · udp':'');
  $('v').textContent=(T.voltage||0).toFixed(2);$('lr').textContent=(T.loopRate||0).toFixed(0)+' Hz';
  $('jit').textContent='jitter '+(st.jitterUs||0).toFixed(0)+' us · body '+(st.loopBodyUs||0).toFixed(0)+'/'+(st.loopBodyMaxUs||0).toFixed(0)+' us · missed '+(st.missedTicks||0);
  $('agl').textContent=(bar.agl||0).toFixed(2);$('vz').textContent=(bar.vz||0).toFixed(2);$('conf').textContent=(bar.conf||0).toFixed(2);
  for(let i=0;i<4;i++)$('m'+i).style.height=Math.max(2,(T.motors&&T.motors[i]||0)*100)+'%';
  document.querySelectorAll('[data-mode]').forEach(b=>b.classList.toggle('on',b.dataset.mode===T.mode));
  document.querySelectorAll('[data-fm]').forEach(b=>b.classList.toggle('on',b.dataset.fm===T.mode));
  $('fAh').classList.toggle('on',!!(T.rc&&T.rc.althold));
  $('dev').textContent='uptime '+((st.uptimeMs||0)/1000).toFixed(0)+' s · imu '+(st.imuOk?'ok':'FAULT')+' · baro '+(st.baroOk?'ok':'n/a')+' · gyro cal '+(st.calibrated?'yes':'NO')+(st.otaPending?' · OTA pending':'');
  for(const id of ['cArm','fArm']){$(id).textContent=armed?'ARMED':'disarmed';$(id).className='chip '+(armed?'bad':'ok')}
  $('cBat').textContent=volt;$('fBat').textContent=volt;$('fMode').textContent=T.mode;
  $('fAlt').textContent='alt '+(bar.agl||0).toFixed(1)+' m';
  if(armed!==lastArmed){buzz(armed?[40,60,40]:200);lastArmed=armed}
  if(fs&&fs!==lastFs)buzz([300,100,300]);lastFs=fs;
  let w='';if(fs)w='⚠ '+fsText(fs);else if(lk.pilot&&lk.pilot!=='none'&&flyOn&&wsOk&&!amPilot)w='VIEW ONLY — another device is flying';
  else if(!st.calibrated)w='Gyro not calibrated (Overview → CAL GYRO)';
  $('warn').textContent=w;$('warn').className=fs?'bad':'warn';
  tuneRender();
  connChips();
}
function connChips(){
  const s=wsOk?('WS '+(rtt!=null?rtt.toFixed(0)+' ms':'')):(T?'HTTP (slow)':'offline');
  for(const id of ['cConn','fConn']){$(id).textContent=s;$(id).className='chip '+(wsOk?'ok':(T?'warn':'bad'))}
}

/* ---------- virtual sticks ---------- */
function Stick(el,o){
  const k=el.querySelector('.knob');this.x=0;this.y=o.y0||0;let id=null,sx=0,sy=0,bx=0,by=0;
  const R=()=>el.clientWidth*0.36;
  const draw=()=>{k.style.transform='translate('+(this.x*R())+'px,'+(-this.y*R())+'px)'};
  const mv=e=>{const r=R();
    this.x=Math.max(-1,Math.min(1,bx+(e.clientX-sx)/r));
    this.y=Math.max(-1,Math.min(1,by-(e.clientY-sy)/r));draw()};
  el.addEventListener('pointerdown',e=>{if(id!==null)return;id=e.pointerId;el.setPointerCapture(id);
    sx=e.clientX;sy=e.clientY;bx=o.springX?0:this.x;by=o.springY?0:this.y;e.preventDefault()});
  el.addEventListener('pointermove',e=>{if(e.pointerId===id)mv(e)});
  const end=e=>{if(e.pointerId!==id)return;id=null;if(o.springX)this.x=0;if(o.springY)this.y=0;draw()};
  el.addEventListener('pointerup',end);el.addEventListener('pointercancel',end);el.addEventListener('lostpointercapture',end);
  this.reset=()=>{this.x=0;this.y=o.y0||0;draw()};draw();window.addEventListener('resize',draw);
}
const sL=new Stick($('sL'),{springX:true,springY:false,y0:-1});   // throttle sticky, yaw springs
const sR=new Stick($('sR'),{springX:true,springY:true});
const expo=v=>{const e=+S.expo||0;return v*(1-e)+v*v*v*e};
function gamepad(){
  if(!S.gamepad||!navigator.getGamepads)return null;
  for(const g of navigator.getGamepads()){if(!g||!g.connected)continue;
    const dz=v=>Math.abs(v)<0.06?0:v;
    if(g.buttons[1]&&g.buttons[1].pressed&&T&&T.armed)kill();
    return{yaw:dz(g.axes[0]||0),roll:dz(g.axes[2]||0),pitch:-dz(g.axes[3]||0),thr:g.buttons[7]?g.buttons[7].value:0}}
  return null;
}
function ctl(){
  const gp=gamepad();
  const rx=gp?gp.roll:sR.x,ry=gp?gp.pitch:sR.y,yx=gp?gp.yaw:sL.x,t=gp?gp.thr:(sL.y+1)/2;
  const m=(T&&T.mode)||'STAB',thrust=Math.max(0,Math.min(1,t))*(+S.thrMax||1);
  let roll,pitch,yaw;
  if(m==='RAW'){const k=+S.rawScale||0.3;roll=expo(rx)*k;pitch=-expo(ry)*k;yaw=expo(yx)*k}
  else if(m==='ACRO'){roll=expo(rx)*S.maxRate;pitch=-expo(ry)*S.maxRate;yaw=expo(yx)*S.maxYaw}
  else{roll=expo(rx)*S.maxAng;pitch=-expo(ry)*S.maxAng;yaw=expo(yx)*S.maxYaw}  // stick up = nose down
  const r3=v=>Math.round(v*1000)/1000;
  return{thrust:r3(thrust),roll:r3(roll),pitch:r3(pitch),yaw:r3(yaw)};
}

/* ---------- control loop: 50 Hz over WebSocket, 10 Hz HTTP fallback ---------- */
let tick=0;
setInterval(async()=>{
  tick++;let c=null;
  if(flyOn&&!document.hidden)c=ctl();
  else if(tuneOn()&&!document.hidden){c={thrust:+$('tthr').value,roll:0,pitch:0,yaw:0};$('tthv').textContent=c.thrust.toFixed(2)}
  else if($('ven').checked&&!document.hidden){c={thrust:+$('thr').value,roll:+$('rol').value,pitch:+$('pit').value,yaw:+$('yv').value};
    if(T&&T.mode==='RAW'){const k=+S.rawScale||0.3;c.roll*=k/30;c.pitch*=k/30;c.yaw*=k/120}   // RAW wants torque -1..1, not degrees
    $('tvt').textContent=c.thrust.toFixed(2);$('tvr').textContent=+c.roll.toFixed(2);$('tvp').textContent=+c.pitch.toFixed(2);$('tvy').textContent=+c.yaw.toFixed(2)}
  if(!c)return;
  if(flyOn){$('fThr').textContent='thr '+Math.round(c.thrust*100)+'%';$('armBtn').disabled=c.thrust>0.04||!!(T&&T.armed)}
  if(wsSend(c))return;
  if(tick%5||httpBusy)return;httpBusy=true;try{await fetch('/control',{method:'POST',body:JSON.stringify(c)})}catch(e){}httpBusy=false;
},20);

/* ---------- hold-to-arm ---------- */
(()=>{const b=$('armBtn'),bar=b.querySelector('i');let t0=0,iv=0;
  const stop=()=>{t0=0;clearInterval(iv);iv=0;bar.style.width='0'};
  const step=()=>{if(!t0)return;const p=Math.min(1,(performance.now()-t0)/800);bar.style.width=(p*100)+'%';
    if(p>=1){stop();armReq()}};
  b.addEventListener('pointerdown',e=>{if(b.disabled)return toast('throttle to zero to arm');
    t0=performance.now();clearInterval(iv);iv=setInterval(step,30);e.preventDefault()});
  ['pointerup','pointerleave','pointercancel'].forEach(n=>b.addEventListener(n,stop));
})();

/* ---------- fly screen ---------- */
function openFly(){
  try{if(!localStorage.getItem('nfcAck')){if(!confirm('Touch controller really moves the motors.\nFirst time: props OFF and verify directions.\nKeep this screen on: if it is hidden the drone disarms.'))return;localStorage.setItem('nfcAck','1')}}catch(e){}
  flyOn=true;$('fly').classList.add('on');document.body.classList.add('flying');sL.reset();sR.reset();fullscreen();
}
function closeFly(){if(T&&T.armed&&!confirm('Still armed: leaving stops control and the link-loss failsafe will level off, descend and disarm. Leave?'))return;
  flyOn=false;$('fly').classList.remove('on');document.body.classList.remove('flying');if(document.fullscreenElement)document.exitFullscreen().catch(()=>{})}
function fullscreen(){const d=document.documentElement;
  if(!document.fullscreenElement&&d.requestFullscreen)d.requestFullscreen({navigationUI:'hide'}).then(()=>{try{screen.orientation.lock('landscape').catch(()=>{})}catch(e){}}).catch(()=>{})}
document.querySelectorAll('#flyCfg [data-k]').forEach(i=>{const k=i.dataset.k;
  if(i.type==='checkbox')i.checked=!!S[k];else i.value=S[k];
  i.addEventListener('change',()=>{S[k]=i.type==='checkbox'?i.checked:(+i.value||DEF[k]);saveS()})});
$('fly').addEventListener('contextmenu',e=>e.preventDefault());

/* ---------- tabs ---------- */
function tab(b){document.querySelectorAll('nav button').forEach(x=>x.classList.toggle('on',x===b));
  document.querySelectorAll('.tab').forEach(x=>x.classList.toggle('on',x.id===b.dataset.t));if(b.dataset.t==='t-pa'||b.dataset.t==='t-tu')pollParams();if(b.dataset.t!=='t-tu')$('tthr').value=0}
function venChange(c){if(c.checked&&!confirm('Careful: these really move the vehicle. Props off until verified.'))c.checked=false}

/* ---------- params ---------- */
async function pollParams(){try{params=(await(await fetch('/params')).json()).params;renderParams()}catch(e){}}
function renderParams(){const f=($('pf').value||'').toUpperCase();
  let h='<tr><th>name</th><th>value</th><th>range</th><th></th></tr>';
  for(const p of params){if(f&&!p.name.includes(f))continue;
    h+='<tr><td title="'+p.desc+'">'+p.name+'<div class="dim" style="font-size:.7rem">'+p.desc+'</div></td><td><input type="text" id="pv_'+p.name+'" value="'+p.value+'"></td>'+
       '<td class="dim">'+(p.type==='str'?'text':p.min+'..'+p.max)+'</td><td><button onclick="setP(\''+p.name+'\')">set</button></td></tr>'}
  $('pt').innerHTML=h}
async function setP(n){const p=params.find(x=>x.name===n),raw=$('pv_'+n).value;
  const v=p&&p.type!=='str'?Number(raw):raw;if(p&&p.type!=='str'&&!isFinite(v))return toast('not a number');
  const j=await http('/param',{name:n,value:v});if(j&&j.ok)toast(n+' = '+raw+' (live)');pollParams()}

/* ---------- auto-tune (front end: the relay itself runs in the firmware) ---------- */
function tuneOn(){return $('ten').checked&&$('t-tu').classList.contains('on')}
function tenChange(c){if(c.checked&&!confirm('Auto-tune spins the motors and rocks the drone on the chosen axis.\nProps on only with a tether or in a very safe hover, never held in a hand.\nThis page becomes the pilot while the Tune tab is open.'))c.checked=false;
  if(!c.checked)$('tthr').value=0}
function tuneGo(){if(!$('ten').checked)return toast('tick "enable" first');
  send({cmd:'tune',axis:+$('tax').value,amp:+$('tamp').value},'/cmd');$('tapply').disabled=true}
function tuneStop(){send({cmd:'tunestop'},'/cmd')}
const TAX=['roll','pitch','yaw'];
function pv(n){const p=params.find(x=>x.name===n);return p?p.value:null}
function tuneProposal(tn){const s=+$('tscl').value||0.8,ax=tn.axis;
  return ax<2?[['PID_RP_P',tn.kp*s],['PID_RP_I',tn.ki*s],['PID_RP_D',tn.kd*s]]:[['PID_Y_P',tn.kp*s],['PID_Y_I',tn.ki*s]]}
function tuneRender(){const tn=(T&&T.tune)||{state:0};const names=['idle','running','done','aborted'];
  let txt=names[tn.state]||'idle';
  if(tn.state===1)txt='running on '+TAX[tn.axis]+' — cycle '+tn.cycles+' (keep thrust steady; STOP aborts)';
  if(tn.state===3)txt='aborted: '+tn.reason;
  if(tn.state===2)txt='done on '+TAX[tn.axis];
  $('tst').textContent=txt;$('tst').className=tn.state===3?'bad':tn.state===2?'ok':'dim';
  let h='';
  if(tn.state===2){
    h='<tr><th>Ku</th><th>Tu</th><th>rate amp</th></tr><tr><td>'+tn.ku.toFixed(3)+'</td><td>'+(tn.tu*1000).toFixed(0)+' ms</td><td>'+(tn.amp*57.3).toFixed(0)+' deg/s</td></tr>'+
      '<tr><th>param</th><th>now</th><th>proposed</th></tr>';
    for(const [n,v] of tuneProposal(tn)){const c=pv(n);h+='<tr><td>'+n+'</td><td>'+(c==null?'?':c)+'</td><td>'+(+v.toPrecision(4))+'</td></tr>'}}
  if($('tres').dataset.h!==h){$('tres').dataset.h=h;$('tres').innerHTML=h}
  $('tapply').disabled=tn.state!==2;
  document.querySelectorAll('#t-tu [data-mode]').forEach(b=>b.classList.toggle('on',T&&b.dataset.mode===T.mode))}
async function tuneApply(){const tn=T&&T.tune;if(!tn||tn.state!==2)return;
  if(!confirm('Write the proposed rate gains to the drone (live)?'))return;
  for(const [n,v] of tuneProposal(tn)){const j=await http('/param',{name:n,value:+v.toPrecision(4)});if(!j||!j.ok)return}
  toast('gains applied');pollParams()}

/* ---------- OTA ---------- */
async function ota(){const f=$('fw').files[0];if(!f)return toast('pick a .bin first');
  if(T&&T.armed)return toast('disarm before OTA');$('otast').textContent='uploading…';
  const fd=new FormData();fd.append('firmware',f,f.name);
  try{const r=await fetch('/update',{method:'POST',body:fd});const j=await r.json().catch(()=>({}));
    $('otast').textContent=r.ok?'done, rebooting':'rejected: '+(j.error||r.status)}catch(e){$('otast').textContent='upload failed (connection lost, or refused while armed)'}}

document.addEventListener('visibilitychange',()=>{if(document.hidden&&T&&T.armed)buzz(500)});
wsConnect();pollParams();connChips();setInterval(connChips,1000);
</script>
</body>
</html>)HTML";

}  // namespace fc
