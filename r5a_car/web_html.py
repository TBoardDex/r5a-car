HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<title>R5A 遥控车</title>
<style>
*{box-sizing:border-box;margin:0;padding:0;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none}
html,body{height:100%;background:#0e1117;color:#e6edf3;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;overflow-x:hidden;overflow-y:auto;overscroll-behavior-y:contain}
#app{display:flex;flex-direction:column;min-height:100%;max-width:520px;margin:0 auto;padding:10px 14px env(safe-area-inset-bottom)}
header{display:flex;align-items:center;justify-content:space-between;padding:4px 0 8px}
header h1{font-size:17px;font-weight:600;letter-spacing:.5px}
.badge{font-size:12px;padding:4px 9px;border-radius:999px;background:#1b222c;color:#8b949e}
.badge.on{background:#123322;color:#3fb950}
.badge.off{background:#3a1c1c;color:#f85149}
.badge.warn{background:#3a2c10;color:#e3b341}
#stats{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-bottom:6px}
#lidarbar{display:flex;align-items:center;gap:6px;margin-bottom:8px;background:#161b22;border:1px solid #21262d;border-radius:8px;padding:6px 10px;font-size:12px}
#lidarbar .lb{color:#8b949e}
#lidarbar .lv{font-weight:600;font-variant-numeric:tabular-nums}
#lidarbar .lv.near{color:#f85149}
#lidarbar .lv.mid{color:#e3b341}
#avoidBtn{margin-left:auto;border:1px solid #30363d;background:#21262d;color:#c9d1d9;border-radius:6px;padding:4px 10px;font-size:11px;touch-action:none}
#avoidBtn.on{background:#123322;border-color:#2ea043;color:#3fb950}
#autoBtn{border:1px solid #30363d;background:#21262d;color:#c9d1d9;border-radius:6px;padding:4px 10px;font-size:11px;touch-action:none}
#autoBtn.on{background:#1f6feb;border-color:#58a6ff;color:#fff}
.stat{background:#161b22;border:1px solid #21262d;border-radius:8px;padding:6px 4px;text-align:center}
.stat .k{font-size:10px;color:#8b949e}
.stat .v{font-size:15px;font-weight:600;font-variant-numeric:tabular-nums;margin-top:2px}
#stage{flex:1;display:flex;flex-direction:column;align-items:center;justify-content:center;position:relative;gap:4px}
#radar{width:min(56vw,220px);height:min(56vw,220px);border-radius:50%;background:radial-gradient(circle at center,#10171f 0%,#0a0e13 100%);border:1px solid #30363d;box-shadow:inset 0 0 20px rgba(0,0,0,.6)}
#pad{width:min(48vw,190px);height:min(48vw,190px);border-radius:50%;background:radial-gradient(circle at center,#1c2430 0%,#131922 70%);border:2px solid #30363d;position:relative;touch-action:none;box-shadow:inset 0 0 30px rgba(0,0,0,.5)}
#pad:before,#pad:after{content:"";position:absolute;background:#21262d}
#pad:before{left:50%;top:8%;bottom:8%;width:1px;transform:translateX(-.5px)}
#pad:after{top:50%;left:8%;right:8%;height:1px;transform:translateY(-.5px)}
#knob{position:absolute;left:50%;top:50%;width:44%;height:44%;border-radius:50%;background:linear-gradient(145deg,#58a6ff,#1f6feb);box-shadow:0 4px 18px rgba(31,111,235,.5);transform:translate(-50%,-50%);transition:box-shadow .15s}
#pad.active #knob{box-shadow:0 0 26px rgba(88,166,255,.85)}
.pad-label{position:absolute;font-size:10px;color:#6e7681;pointer-events:none}
.pl-f{top:6px;left:50%;transform:translateX(-50%)}.pl-b{bottom:6px;left:50%;transform:translateX(-50%)}
.pl-l{left:10px;top:50%;transform:translateY(-50%)}.pl-r{right:10px;top:50%;transform:translateY(-50%)}
#hint{font-size:11px;color:#6e7681;margin-top:6px;text-align:center}
#avoidcfg{display:flex;gap:12px;padding:2px 0 4px}
#avoidcfg .ac{flex:1}
#avoidcfg label{display:block;font-size:11px;color:#8b949e;margin-bottom:3px}
#avoidcfg input{width:100%;accent-color:#e3b341;height:20px}
#controls{display:flex;align-items:center;gap:12px;padding:4px 0 4px}
#speed{flex:1}
#speed label{display:block;font-size:11px;color:#8b949e;margin-bottom:5px}
#speed input{width:100%;accent-color:#58a6ff;height:22px}
#estop{width:92px;height:48px;border:none;border-radius:10px;background:#da3633;color:#fff;font-size:14px;font-weight:700;letter-spacing:1px;touch-action:none}
#estop:active{background:#b62324;transform:scale(.97)}
#dirs{display:flex;gap:8px;justify-content:center;margin-bottom:6px}
.dbtn{background:#21262d;border:1px solid #30363d;color:#c9d1d9;border-radius:8px;padding:7px 0;font-size:12px;flex:1;touch-action:none}
.dbtn:active{background:#388bfd;border-color:#388bfd;color:#fff}
</style>
</head>
<body>
<div id="app">
  <header>
    <h1>R5A 遥控车</h1>
    <span style="display:flex;gap:6px">
      <span id="link" class="badge">连接中</span>
    </span>
  </header>
  <div id="stats">
    <div class="stat"><div class="k">电压</div><div class="v" id="sv">--</div></div>
    <div class="stat"><div class="k">目标 vx</div><div class="v" id="stx">0</div></div>
    <div class="stat"><div class="k">实测 vx</div><div class="v" id="svx">0</div></div>
    <div class="stat"><div class="k">实测 wz</div><div class="v" id="swz">0</div></div>
  </div>
  <div id="lidarbar">
    <span class="lb">车头净距</span><span class="lv" id="sfront">--</span>
    <span class="lb">避障</span><span class="lv" id="savoid">--</span>
    <button id="avoidBtn" class="on">避障:开</button>
    <button id="autoBtn">自动行驶</button>
  </div>
  <div id="stage">
    <canvas id="radar" width="220" height="220"></canvas>
    <div id="pad">
      <span class="pad-label pl-f">前进</span><span class="pad-label pl-b">后退</span>
      <span class="pad-label pl-l">左转</span><span class="pad-label pl-r">右转</span>
      <div id="knob"></div>
    </div>
    <div id="hint">拖动摇杆手动控制 · 或开启「自动行驶」自主巡航避障 · 急停可随时停车</div>
  </div>
  <div id="dirs">
    <button class="dbtn" data-vx="300" data-wz="0">前进</button>
    <button class="dbtn" data-vx="-300" data-wz="0">后退</button>
    <button class="dbtn" data-vx="0" data-wz="-800">左转</button>
    <button class="dbtn" data-vx="0" data-wz="800">右转</button>
  </div>
  <div id="avoidcfg">
    <div class="ac"><label>避障转向 <span id="wzval">280</span></label>
      <input id="awz" type="range" min="100" max="800" step="20" value="280"></div>
    <div class="ac"><label>单次时长 <span id="turnval">1.5</span>s</label>
      <input id="aturn" type="range" min="0.4" max="3.0" step="0.1" value="1.5"></div>
  </div>
  <div id="controls">
    <div id="speed">
      <label>最大速度 <span id="spdval">600</span> mm/s</label>
      <input id="spd" type="range" min="150" max="1000" step="50" value="600">
    </div>
    <button id="estop">急停</button>
  </div>
</div>
<script>
const pad=document.getElementById('pad'), knob=document.getElementById('knob');
const link=document.getElementById('link');
const sv=document.getElementById('sv'), stx=document.getElementById('stx');
const svx=document.getElementById('svx'), swz=document.getElementById('swz');
const sfront=document.getElementById('sfront'), savoid=document.getElementById('savoid');
const avoidBtn=document.getElementById('avoidBtn'), autoBtn=document.getElementById('autoBtn');
const radar=document.getElementById('radar'), rctx=radar.getContext('2d');
const awz=document.getElementById('awz'), aturn=document.getElementById('aturn');
const wzval=document.getElementById('wzval'), turnval=document.getElementById('turnval');
let dragging=false, lastSent=0, pointerId=null, cfgLoaded=false;

function drawRadar(L, avoidActive, dodgeDir){
  const W=radar.width, cx=W/2, cy=W/2, R=W/2-8, MAXR=5000;
  rctx.clearRect(0,0,W,W);
  // range rings
  rctx.strokeStyle='#21262d'; rctx.lineWidth=1;
  for(const frac of [0.25,0.5,0.75,1.0]){
    rctx.beginPath(); rctx.arc(cx,cy,R*frac,0,Math.PI*2); rctx.stroke();
  }
  rctx.beginPath(); rctx.moveTo(cx-R,cy); rctx.lineTo(cx+R,cy);
  rctx.moveTo(cx,cy-R); rctx.lineTo(cx,cy+R); rctx.stroke();
  // front sector wedge (up = front_angle = car nose)
  const fa=L.cfg?L.cfg.front_angle:0, fh=L.cfg?L.cfg.front_half:45;
  rctx.fillStyle=avoidActive?'rgba(248,81,73,0.16)':'rgba(88,166,255,0.10)';
  rctx.beginPath(); rctx.moveTo(cx,cy);
  rctx.arc(cx,cy,R,(-90-fh)*Math.PI/180,(-90+fh)*Math.PI/180);
  rctx.closePath(); rctx.fill();
  // points: rotate so front_angle points up; colour by bumper-to-obstacle clearance
  const pts=L.points||[];
  const cfg=L.cfg||{};
  const stop=cfg.stop_dist||250, slow=cfg.slow_dist||800;
  const cl=cfg.car_length||300, cw=cfg.car_width||220;
  const scale=R/MAXR;
  for(let a=0;a<360;a++){
    const d=pts[a]; if(!d) continue;
    const rel=(a-fa+540)%360-180;          // -180..180 relative to nose
    const ang=(rel-90)*Math.PI/180;        // rel=0 -> up (-90deg)
    const r=Math.min(d,MAXR)*scale;
    const x=cx+Math.cos(ang)*r, y=cy+Math.sin(ang)*r;
    // 扣除车身占据的长/宽，得到车头/车身到障碍物的净距
    const rad=Math.abs(rel*Math.PI/180);
    const ca=Math.abs(Math.cos(rad)), sa=Math.abs(Math.sin(rad));
    const bodyR=(ca<1e-6)?cw/2:(sa<1e-6)?cl/2:Math.min((cl/2)/ca,(cw/2)/sa);
    const net=Math.max(0,d-bodyR);
    rctx.fillStyle=net<=stop?'#f85149':(net<slow?'#e3b341':'#3fb950');
    rctx.beginPath(); rctx.arc(x,y,2.2,0,Math.PI*2); rctx.fill();
  }
  // car body footprint (300 x 220 mm, nose up), to scale with the radar
  const bw=cw*scale, bl=cl*scale;
  rctx.fillStyle='rgba(88,166,255,0.25)';
  rctx.strokeStyle='#58a6ff'; rctx.lineWidth=1.2;
  rctx.fillRect(cx-bw/2, cy-bl/2, bw, bl);
  rctx.strokeRect(cx-bw/2, cy-bl/2, bw, bl);
  rctx.fillStyle='#58a6ff';
  rctx.beginPath(); rctx.moveTo(cx,cy-bl/2-2); rctx.lineTo(cx-3.5,cy-bl/2+5); rctx.lineTo(cx+3.5,cy-bl/2+5); rctx.closePath(); rctx.fill();
  // dodge arrow
  if(dodgeDir!==0){
    rctx.fillStyle='#e3b341'; rctx.font='bold 12px sans-serif'; rctx.textAlign='center';
    rctx.fillText(dodgeDir<0?'↶ 绕行左':'↷ 绕行右',cx,cy-R+14);
  }
}

function post(vx,vy,wz){
  fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({vx:Math.round(vx),vy:0,wz:Math.round(wz)})}).catch(()=>{});
}
function setKnob(nx,ny){
  knob.style.transform=`translate(calc(-50% + ${nx*36}%), calc(-50% - ${ny*36}%))`;
}
function onMove(e){
  const r=pad.getBoundingClientRect();
  const cx=r.left+r.width/2, cy=r.top+r.height/2;
  let nx=(e.clientX-cx)/(r.width/2), ny=-(e.clientY-cy)/(r.height/2);
  const len=Math.hypot(nx,ny);
  if(len>1){nx/=len;ny/=len;}
  if(Math.abs(nx)<0.08) nx=0;
  if(Math.abs(ny)<0.08) ny=0;
  setKnob(nx,ny);
  const max=+document.getElementById('spd').value;
  const vx=ny*max;
  let wz=nx*1000;
  if(vx<0) wz=-wz;   // 倒车时转向反向，保证摇杆左右与直觉一致
  const now=performance.now();
  if(now-lastSent>55){post(vx,0,wz);lastSent=now;}
}
function endDrag(){
  if(!dragging) return;
  dragging=false; pointerId=null; pad.classList.remove('active');
  setKnob(0,0); post(0,0,0);
}
pad.addEventListener('pointerdown',e=>{
  dragging=true; pointerId=e.pointerId; pad.setPointerCapture(e.pointerId);
  pad.classList.add('active'); onMove(e); e.preventDefault();
});
pad.addEventListener('pointermove',e=>{if(dragging&&e.pointerId===pointerId){onMove(e);e.preventDefault();}});
pad.addEventListener('pointerup',endDrag);
pad.addEventListener('pointercancel',endDrag);
pad.addEventListener('lostpointercapture',endDrag);

document.querySelectorAll('.dbtn').forEach(b=>{
  const start=e=>{e.preventDefault();post(+b.dataset.vx,0,+b.dataset.wz);};
  const stop=e=>{e.preventDefault();post(0,0,0);};
  b.addEventListener('pointerdown',start);
  b.addEventListener('pointerup',stop);
  b.addEventListener('pointercancel',stop);
  b.addEventListener('pointerleave',stop);
});
document.getElementById('estop').addEventListener('pointerdown',e=>{
  e.preventDefault();
  fetch('/api/stop',{method:'POST'}).catch(()=>{});
  setKnob(0,0); dragging=false;
});
document.getElementById('spd').addEventListener('input',e=>{
  document.getElementById('spdval').textContent=e.target.value;
});
function postCfg(obj){
  fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify(obj)}).catch(()=>{});
}
awz.addEventListener('input',e=>{ wzval.textContent=e.target.value; });
awz.addEventListener('change',e=>{ postCfg({avoid_wz:+e.target.value}); });
aturn.addEventListener('input',e=>{ turnval.textContent=(+e.target.value).toFixed(1); });
aturn.addEventListener('change',e=>{ postCfg({avoid_max_turn:+e.target.value}); });
avoidBtn.addEventListener('pointerdown',e=>{
  e.preventDefault();
  const on=!avoidBtn.classList.contains('on');
  fetch('/api/avoid',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({enabled:on})}).catch(()=>{});
});
autoBtn.addEventListener('pointerdown',e=>{
  e.preventDefault();
  const on=!autoBtn.classList.contains('on');
  fetch('/api/auto',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({enabled:on,vx:+document.getElementById('spd').value})}).catch(()=>{});
});

async function poll(){
  try{
    const r=await fetch('/api/status',{cache:'no-store'});
    const d=await r.json();
    link.textContent=d.tty_ok?'已连接':'串口异常';
    link.className='badge '+(d.tty_ok?'on':'off');
    sv.textContent=d.voltage?d.voltage.toFixed(2)+'V':'--';
    svx.textContent=d.vx;
    swz.textContent=d.wz;
    const L=d.lidar||{};
    if(!cfgLoaded && L.cfg){
      cfgLoaded=true;
      if(L.cfg.avoid_wz!=null){awz.value=L.cfg.avoid_wz; wzval.textContent=L.cfg.avoid_wz;}
      if(L.cfg.avoid_max_turn!=null){aturn.value=L.cfg.avoid_max_turn; turnval.textContent=(+L.cfg.avoid_max_turn).toFixed(1);}
    }
    const stop=(L.cfg?L.cfg.stop_dist:250), slow=(L.cfg?L.cfg.slow_dist:800);
    sfront.textContent=L.ok && L.front!=null ? L.front.toFixed(2)+'mm' : (L.ok?'无遮挡':'--');
    sfront.className='lv'+(L.front!=null && L.front<=stop?' near':(L.front!=null && L.front<slow?' mid':''));
    if(!L.ok){savoid.textContent='雷达离线';savoid.className='lv';}
    else if(d.backing_up){savoid.textContent='倒车避让';savoid.className='lv near';}
    else if(d.dodge_dir!==0){savoid.textContent=d.dodge_dir<0?'绕行左':'绕行右';savoid.className='lv near';}
    else if(d.avoid_active){savoid.textContent='减速';savoid.className='lv mid';}
    else{savoid.textContent=d.avoid_enabled?'正常':'已关闭';savoid.className='lv';}
    avoidBtn.classList.toggle('on',!!d.avoid_enabled);
    avoidBtn.textContent=d.avoid_enabled?'避障:开':'避障:关';
    autoBtn.classList.toggle('on',!!d.auto_drive);
    autoBtn.textContent=d.auto_drive?'停止自动':'自动行驶';
    stx.textContent=d.auto_drive?'自动('+d.cruise_vx+')':d.target[0];
    drawRadar(L,d.avoid_active,d.dodge_dir||0);
  }catch(e){
    link.textContent='离线'; link.className='badge off';
  }
}
setInterval(poll,300); poll();
</script>
</body>
</html>
"""
