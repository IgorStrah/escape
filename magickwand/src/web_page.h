#pragma once
#include <Arduino.h>

// Веб-морда палочки одной страницей, без внешних библиотек (в сети квеста может не быть интернета).
static const char PAGE_HTML[] PROGMEM = R"HTMLPAGE(<!doctype html>
<html lang="ru"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Палочка</title>
<style>
:root{--bg:#14121a;--card:#1f1c28;--fg:#ece8f4;--mut:#9a93ab;--acc:#b48cff;--ok:#4fd18b;--bad:#ff6b6b;--warn:#f5c04a;--line:#2e2a3a}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.4 system-ui,-apple-system,sans-serif}
header{position:sticky;top:0;background:#1a1722;border-bottom:1px solid var(--line);padding:8px 12px;z-index:5}
.row{display:flex;flex-wrap:wrap;gap:8px;align-items:center}
.sp{flex:1}
nav{display:flex;gap:4px;margin-top:6px;overflow-x:auto}
nav button{background:none;border:1px solid var(--line);color:var(--mut);padding:6px 12px;border-radius:16px;white-space:nowrap}
nav button.on{background:var(--acc);color:#14121a;border-color:var(--acc);font-weight:600}
main{max-width:860px;margin:0 auto;padding:10px 12px 40px}
section{display:none}section.on{display:block}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px;margin:10px 0}
.mut{color:var(--mut)}.small{font-size:12px}
.pill{padding:2px 10px;border-radius:12px;background:#2c2838;font-size:13px}
.pill.armed{background:var(--warn);color:#14121a}.pill.capture{background:var(--bad);color:#fff}
.big{font-size:26px;font-weight:700}
.okc{color:var(--ok)}.badc{color:var(--bad)}.warnc{color:var(--warn)}
button,.btn{background:#2e2a3a;color:var(--fg);border:1px solid #3d384c;border-radius:8px;padding:7px 12px;font:inherit;cursor:pointer;text-decoration:none;display:inline-block}
button:active{transform:scale(.97)}
button.pri{background:var(--acc);color:#14121a;border-color:var(--acc);font-weight:600}
button.danger{border-color:var(--bad);color:var(--bad)}
input,select{background:#14121a;color:var(--fg);border:1px solid #3d384c;border-radius:8px;padding:6px 8px;font:inherit;max-width:100%}
input[type=number]{width:90px}
input[type=checkbox]{width:18px;height:18px;vertical-align:middle}
label{display:inline-flex;gap:6px;align-items:center}
canvas{width:100%;display:block;touch-action:none;background:#16131e;border-radius:8px;margin-top:6px}
.c3d{height:300px}.c3s{height:200px}.ch{height:90px}
.lg{font-size:12px;color:var(--mut);margin-top:2px}
.bar{height:8px;background:#2c2838;border-radius:4px;overflow:hidden;margin-top:3px}
.bar i{display:block;height:100%}
.srow{margin:6px 0}
.chip{display:inline-flex;gap:4px;align-items:center;background:#2a2635;border:1px solid #3d384c;border-radius:14px;padding:3px 4px 3px 10px;margin:3px 4px 3px 0;font-size:13px}
.chip button{padding:2px 7px;border-radius:10px;font-size:12px}
.chip.empty{opacity:.45;padding-right:10px}
.num{display:inline-block;min-width:26px;height:26px;border-radius:13px;background:var(--acc);color:#14121a;text-align:center;font-weight:700;line-height:26px}
.grid{display:grid;grid-template-columns:1fr auto;gap:6px 10px;align-items:center}
.grid input[type=text]{width:180px}
table{border-collapse:collapse;width:100%}td{padding:3px 6px;border-bottom:1px solid var(--line);font-size:14px}
h3{margin:0 0 8px;font-size:16px}
#toast{position:fixed;left:50%;bottom:18px;transform:translateX(-50%);background:#2e2a3a;border:1px solid var(--acc);padding:8px 14px;border-radius:10px;display:none;z-index:9}
</style></head><body>
<header>
  <div class="row"><b id="hName">палочка</b><span id="hNet" class="mut small"></span><span class="sp"></span><span id="hSt" class="pill">…</span></div>
  <nav><button data-t="train" class="on">Тренировка</button><button data-t="spells">Заклинания</button><button data-t="set">Настройки</button><button data-t="diag">Самотест</button></nav>
</header>
<main>

<section id="t-train" class="on">
  <div class="card"><div id="resName" class="big mut">Замри — палочка задрожит — колдуй</div><div id="resInfo" class="mut"></div></div>
  <div class="card">
    <div class="row"><h3>Попытка</h3><span class="sp"></span><label class="small"><input type="checkbox" id="ovl" checked> эталон поверх</label></div>
    <canvas id="cv3d" class="c3d"></canvas>
    <div class="lg">Путь кончика по сфере вокруг руки. Тяни — повернуть. Синий → красный: начало → конец. Пунктир — ближайший эталон.</div>
    <canvas id="cvTw" class="ch"></canvas><div class="lg">Проворот вокруг оси, °</div>
    <canvas id="cvAc" class="ch"></canvas><div class="lg">Ускорение без гравитации, g: <span style="color:#ff7b7b">вперёд</span> <span style="color:#7bdc8f">влево</span> <span style="color:#7bb4ff">вверх</span></div>
  </div>
  <div class="card">
    <h3>Сохранить эту попытку как эталон</h3>
    <div class="row"><select id="recSpell"></select><button class="pri" id="recAdd">Добавить</button></div>
    <div class="row" style="margin-top:6px"><span class="mut small">или заменить:</span><select id="recSlot"></select><button id="recRep">Заменить</button></div>
    <div id="recMsg" class="mut small"></div>
  </div>
  <div class="card"><h3>Близость к заклинаниям</h3><div class="mut small">Меньше — ближе. Черта — порог заклинания.</div><div id="scores"></div></div>
  <div class="card"><div class="row"><h3>Сейчас</h3><span id="liveSt" class="mut small"></span></div><canvas id="cvLive" class="c3s"></canvas></div>
  <div class="card"><h3>Последние попытки</h3><table id="hist"></table></div>
</section>

<section id="t-spells">
  <div class="card">
    <div class="row"><h3>Просмотр</h3><span id="viewTitle" class="mut small"></span></div>
    <canvas id="sv3d" class="c3d"></canvas>
    <canvas id="svTw" class="ch"></canvas><div class="lg">Проворот, °</div>
    <canvas id="svAc" class="ch"></canvas><div class="lg">Ускорение, g</div>
  </div>
  <div id="spellList"></div>
  <div class="card">
    <h3>Обмен эталонами между палочками</h3>
    <div class="row"><a class="btn" href="/api/export">Скачать все</a><input type="file" id="impFile"><button id="impBtn">Загрузить файл</button></div>
    <div class="row" style="margin-top:6px"><input id="copyFrom" placeholder="wand-1.local или IP"><button id="copyBtn">Скопировать с другой палочки</button></div>
    <div class="mut small">Загрузка заменяет все заклинания и эталоны этой палочки.</div>
    <div id="xMsg" class="mut small"></div>
  </div>
</section>

<section id="t-set">
  <div id="setForm"></div>
  <div class="card"><button class="pri" id="setSave">Сохранить настройки</button> <span id="setMsg" class="mut small"></span></div>
  <div class="card">
    <h3>Калибровка оси</h3>
    <div class="mut small">Держи палочку неподвижно кончиком строго вверх и нажми. Нужна один раз после сборки (как бы ни был припаян датчик).</div>
    <div class="row" style="margin-top:6px"><button id="calBtn">Кончик вверх — запомнить</button><span id="calMsg" class="mut small"></span></div>
  </div>
  <div class="card">
    <h3>Скорость распознавания</h3>
    <div class="row"><label>Эталонов <input type="number" id="benchN" value="60"></label><button id="benchBtn">Замерить</button><span id="benchMsg" class="mut small"></span></div>
  </div>
  <div class="card">
    <h3>Прошивка по воздуху</h3>
    <div class="row"><input type="file" id="otaFile" accept=".bin"><button id="otaBtn">Залить</button></div>
    <div id="otaMsg" class="mut small">Файл .pio/build/c3/firmware.bin. Если новая прошивка за 5 минут не поднимет сеть — откатится сама.</div>
  </div>
  <div class="card"><button class="danger" id="rebootBtn">Перезагрузить палочку</button></div>
</section>

<section id="t-diag">
  <div class="card"><h3>Датчик движения</h3><table id="diagT"></table></div>
  <div class="card">
    <h3>Проверка подключения</h3>
    <div class="row"><button data-test="ready">Вибро «готов»</button><button data-test="ok">Вибро «ушло»</button><button data-test="lumos">Люмос</button><button data-test="led">Кончик белым 2 с</button></div>
    <div class="row" style="margin-top:6px"><input id="irCode" value="1111000001"><button id="irBtn">Послать ИК</button><span class="mut small">ИК виден в камеру телефона</span></div>
  </div>
</section>

</main>
<div id="toast"></div>
<script>
const $=s=>document.querySelector(s), $$=s=>document.querySelectorAll(s);
let TAB='train', SP=null, ST={}, lastSeq=-1, att=null, liveSeq=0, live=[], tplCache={};
const toast=m=>{const t=$('#toast');t.textContent=m;t.style.display='block';clearTimeout(t._h);t._h=setTimeout(()=>t.style.display='none',2500)};
async function J(u,o){const r=await fetch(u,o);return r.json()}
function P(u,d){return J(u,{method:'POST',body:new URLSearchParams(d||{})})}
const esc=s=>String(s).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));

// ---------- вкладки ----------
$$('nav button').forEach(b=>b.onclick=()=>{TAB=b.dataset.t;$$('nav button').forEach(x=>x.classList.toggle('on',x==b));
  $$('section').forEach(s=>s.classList.toggle('on',s.id=='t-'+TAB));
  if(TAB=='spells')loadSpells(); if(TAB=='set')loadSettings(); redrawAll();});

// ---------- 3D ----------
function view3d(cv){const v={cv,yaw:-0.75,pitch:0.4,draw:null};let d=null;
  cv.addEventListener('pointerdown',e=>{d=[e.clientX,e.clientY];cv.setPointerCapture(e.pointerId)});
  cv.addEventListener('pointermove',e=>{if(!d)return;v.yaw+=(e.clientX-d[0])*0.01;v.pitch=Math.max(-1.5,Math.min(1.5,v.pitch+(e.clientY-d[1])*0.01));d=[e.clientX,e.clientY];v.draw&&v.draw()});
  cv.addEventListener('pointerup',()=>d=null);cv.addEventListener('pointercancel',()=>d=null);return v}
function fit(cv){const r=devicePixelRatio||1,w=cv.clientWidth,h=cv.clientHeight;if(cv.width!=w*r||cv.height!=h*r){cv.width=w*r;cv.height=h*r}const c=cv.getContext('2d');c.setTransform(r,0,0,r,0,0);c.clearRect(0,0,w,h);return [c,w,h]}
function proj(v,p,W,H){const cy=Math.cos(v.yaw),sy=Math.sin(v.yaw),cp=Math.cos(v.pitch),sp=Math.sin(v.pitch);
  const x=p[0]*cy-p[1]*sy,y=p[0]*sy+p[1]*cy,z=p[2];const z2=z*cp-x*sp,dp=x*cp+z*sp;const R=Math.min(W,H)*0.42;
  return [W/2-y*R,H/2-z2*R,dp]}
function sphere(v,c,W,H){c.lineWidth=1;
  const seg=(pts)=>{for(let i=1;i<pts.length;i++){const a=proj(v,pts[i-1],W,H),b=proj(v,pts[i],W,H);c.strokeStyle=(a[2]+b[2])/2>0?'rgba(150,140,180,.10)':'rgba(150,140,180,.30)';c.beginPath();c.moveTo(a[0],a[1]);c.lineTo(b[0],b[1]);c.stroke()}};
  for(let la=-60;la<=60;la+=30){const r=Math.cos(la*Math.PI/180),z=Math.sin(la*Math.PI/180),p=[];for(let k=0;k<=48;k++){const t=k/48*2*Math.PI;p.push([r*Math.cos(t),r*Math.sin(t),z])}seg(p)}
  for(let lo=0;lo<180;lo+=30){const p=[],t0=lo*Math.PI/180;for(let k=0;k<=48;k++){const t=k/48*2*Math.PI;p.push([Math.cos(t)*Math.cos(t0),Math.cos(t)*Math.sin(t0),Math.sin(t)])}seg(p)}
  c.font='12px system-ui';c.fillStyle='#9a93ab';
  [[[1.12,0,0],'вперёд'],[[0,0,1.12],'вверх'],[[0,1.12,0],'влево']].forEach(([p,t])=>{const q=proj(v,p,W,H);c.fillText(t,q[0]-18,q[1])});
  const o=proj(v,[0,0,0],W,H);c.fillStyle='#9a93ab';c.beginPath();c.arc(o[0],o[1],3,0,7);c.fill()}
function path(v,c,W,H,pts,opt){if(!pts||pts.length<2)return;const n=pts.length;
  c.setLineDash(opt.dash?[5,5]:[]);c.lineCap='round';
  for(let i=1;i<n;i++){const a=proj(v,pts[i-1],W,H),b=proj(v,pts[i],W,H);const far=(a[2]+b[2])/2>0;
    c.strokeStyle=opt.color||`hsl(${220-220*i/n},90%,62%)`;c.globalAlpha=(far?0.45:1)*(opt.alpha||1);c.lineWidth=(opt.w||3)*(far?0.7:1);
    c.beginPath();c.moveTo(a[0],a[1]);c.lineTo(b[0],b[1]);c.stroke()}
  c.globalAlpha=1;c.setLineDash([]);
  if(!opt.dash){const s=proj(v,pts[0],W,H);c.fillStyle='#4b8bff';c.beginPath();c.arc(s[0],s[1],5,0,7);c.fill();
    const e=proj(v,pts[n-1],W,H);c.fillStyle='#ff5050';c.beginPath();c.arc(e[0],e[1],5,0,7);c.fill()}}
const dirs=p=>p.map(q=>[q[0]/1000,q[1]/1000,q[2]/1000]);
function chart(cv,series){const [c,W,H]=fit(cv);let mn=1e9,mx=-1e9;series.forEach(s=>s.d.forEach(x=>{mn=Math.min(mn,x);mx=Math.max(mx,x)}));
  if(mn>mx){mn=-1;mx=1}if(mn>0)mn=0;if(mx<0)mx=0;if(mx-mn<1e-6){mx+=1;mn-=1}const pad=(mx-mn)*0.1;mn-=pad;mx+=pad;
  const Y=x=>H-(x-mn)/(mx-mn)*H;c.strokeStyle='#3a3548';c.lineWidth=1;c.beginPath();c.moveTo(0,Y(0));c.lineTo(W,Y(0));c.stroke();
  c.fillStyle='#6f6880';c.font='11px system-ui';c.fillText(mx.toFixed(mx-mn>20?0:1),2,11);c.fillText(mn.toFixed(mx-mn>20?0:1),2,H-3);
  series.forEach(s=>{c.strokeStyle=s.c;c.lineWidth=s.w||2;c.setLineDash(s.dash?[4,4]:[]);c.globalAlpha=s.a||1;c.beginPath();
    s.d.forEach((x,i)=>{const X=i/(s.d.length-1)*W;i?c.lineTo(X,Y(x)):c.moveTo(X,Y(x))});c.stroke()});c.setLineDash([]);c.globalAlpha=1}
const COL=['#ff7b7b','#7bdc8f','#7bb4ff'];
function drawSet(v,cvTw,cvAc,main,others){ // main: {pts}, others: [{pts,color}]
  v.draw=()=>{const [c,W,H]=fit(v.cv);sphere(v,c,W,H);(others||[]).forEach(o=>path(v,c,W,H,dirs(o.pts),{dash:o.dash,color:o.color,w:2,alpha:o.alpha||0.9}));
    if(main)path(v,c,W,H,dirs(main.pts),{})};v.draw();
  const tw=[],ac=[];(others||[]).forEach(o=>{tw.push({d:o.pts.map(q=>q[6]/5),c:o.color||'#bbb',dash:o.dash,w:1.5,a:0.8});
    for(let k=0;k<3;k++)ac.push({d:o.pts.map(q=>q[3+k]/1000),c:o.color||COL[k],dash:o.dash,w:1.2,a:0.7})});
  if(main){tw.push({d:main.pts.map(q=>q[6]/5),c:'#f5c04a'});for(let k=0;k<3;k++)ac.push({d:main.pts.map(q=>q[3+k]/1000),c:COL[k]})}
  chart(cvTw,tw);chart(cvAc,ac)}
const V=view3d($('#cv3d')),VL=view3d($('#cvLive')),VS=view3d($('#sv3d'));
async function tplData(s,t){const k=s+'_'+t;if(!tplCache[k])tplCache[k]=await J(`/api/tpl?s=${s}&t=${t}`);return tplCache[k]}

// ---------- тренировка ----------
const spellName=i=>SP&&SP.list[i]?SP.list[i].name:('#'+i);
async function loadAttempt(){att=await J('/api/attempt');renderAttempt()}
async function renderAttempt(){if(!att||!att.seq)return;const r=att.res,ok=r.acc;
  const pre=['','слишком коротко','слишком долго','тряска'][att.pre];
  $('#resName').className='big '+(ok?'okc':'badc');
  $('#resName').textContent=ok?('✓ '+spellName(r.spell)):('✗ '+(pre||r.reason));
  let inf=`${(att.dur/1000).toFixed(2)} с · кончик ${r.ang??"?"}° · ${(r.us/1000).toFixed(1)} мс`;
  if(r.spell>=0)inf=`ближе всего: <b>${esc(spellName(r.spell))}</b> (эталон #${r.tpl+1}) — ${r.score}, порог ${r.thr}`+
    (r.second>=0?` · второе: ${esc(spellName(r.second))} — ${r.secondScore} (${Math.round(r.score*100/Math.max(1,r.secondScore))}%)`:'')+'<br>'+inf+(att.train?' · тренировка':'');
  $('#resInfo').innerHTML=inf;
  let others=[];if($('#ovl').checked&&r.spell>=0&&r.tpl>=0){try{others=[{pts:(await tplData(r.spell,r.tpl)).pts,dash:1,color:'#d8d0ff'}]}catch(e){}}
  drawSet(V,$('#cvTw'),$('#cvAc'),{pts:att.pts},others);
  // близость
  let h='';if(SP){const mx=Math.max(1,...r.best.filter(x=>x>=0),...SP.list.map((s,i)=>s.thr||SP.defThr||0))*1.1;
    SP.list.forEach((s,i)=>{const b=r.best[i];if(b<0)return;const thr=s.thr||SP.defThr||0;const pass=(!thr||b<=thr)&&i>0;
      h+=`<div class="srow"><div class="row small"><span>${i?i:'∅'} · ${esc(s.name)}</span><span class="sp"></span><b class="${pass?'okc':''}">${b}</b></div>
      <div class="bar" style="position:relative"><i style="width:${Math.min(100,b/mx*100)}%;background:${i==r.spell?(ok?'var(--ok)':'var(--warn)'):'#5a5470'}"></i>
      ${thr?`<span style="position:absolute;top:-2px;bottom:-2px;left:${Math.min(100,thr/mx*100)}%;width:2px;background:#fff8"></span>`:''}</div></div>`})}
  $('#scores').innerHTML=h||'<span class="mut small">нет эталонов</span>';
  fillRec(r.spell>0?r.spell:null);loadHist()}
function fillRec(pref){if(!SP)return;const sel=$('#recSpell'),cur=sel.value;
  sel.innerHTML=SP.list.map(s=>`<option value="${s.i}">${s.i?s.i:'∅'} · ${esc(s.name)} (${s.t.filter(x=>x).length}/${SP.maxTpl})</option>`).join('');
  sel.value=cur!==''&&cur!=null&&!pref?cur:(pref!=null?pref:1);fillSlots()}
function fillSlots(){if(!SP)return;const s=SP.list[$('#recSpell').value];if(!s)return;
  $('#recSlot').innerHTML=s.t.map((d,i)=>`<option value="${i}">#${i+1} ${d?(d/1000).toFixed(2)+' с':'пусто'}</option>`).join('')}
$('#recSpell').onchange=fillSlots;$('#ovl').onchange=renderAttempt;
async function rec(t){const s=$('#recSpell').value;const d={s};if(t!=null)d.t=t;const r=await P('/api/rec',d);
  $('#recMsg').textContent=r.ok?`сохранено в «${spellName(s)}» как #${r.t+1}`:r.err;if(r.ok){tplCache={};await loadSpells()}}
$('#recAdd').onclick=()=>rec(null);$('#recRep').onclick=()=>{if(confirm('Заменить эталон?'))rec($('#recSlot').value)};
async function loadHist(){const h=await J('/api/history');$('#hist').innerHTML=h.map(x=>`<tr><td class="mut">#${x.seq}</td><td>${(x.dur/1000).toFixed(2)} с</td>
  <td class="${x.acc?'okc':'badc'}">${x.acc?'✓ '+esc(spellName(x.spell)):'✗ '+esc(x.reason)}</td><td class="mut small">${x.spell>=0?esc(spellName(x.spell))+' '+x.score:''}${x.second>=0?' / '+x.secondScore:''}${x.train?' · трен.':''}</td></tr>`).join('')}
function drawLive(){VL.draw=()=>{const [c,W,H]=fit(VL.cv);sphere(VL,c,W,H);path(VL,c,W,H,live.map(q=>[q[0]/1000,q[1]/1000,q[2]/1000]),{color:'#b48cff',w:2});
  if(live.length){const q=live[live.length-1],p=proj(VL,[q[0]/1000,q[1]/1000,q[2]/1000],W,H);c.fillStyle='#fff';c.beginPath();c.arc(p[0],p[1],6,0,7);c.fill()}};VL.draw()}
const STN={idle:'ждёт замри',armed:'ГОТОВ — колдуй',capture:'запись жеста',cool:'пауза'};
async function pollLive(){if(TAB!='train')return;try{const r=await J('/api/live?since='+liveSeq);liveSeq=r.seq;
  r.p.forEach(q=>live.push(q));if(live.length>40)live=live.slice(-40);if(r.p.length){const q=r.p[r.p.length-1];$('#liveSt').textContent=`|ω| ${q[3]} °/с`}drawLive()}catch(e){}}

// ---------- шапка ----------
const hm=m=>{m=m>=60?Math.round(m/15)*15:Math.max(5,Math.round(m/5)*5);return m>=60?`${Math.floor(m/60)} ч${m%60?' '+(m%60)+' мин':''}`:`${m} мин`};
function batEta(s){if(s.chg){if(s.batMin===0)return ' · заряжен';return s.batMin>0?` · заряжается, до полного ≈${hm(s.batMin)}`:' · заряжается (оценка через пару минут)'}
  return s.batMin>0?` · хватит ≈${hm(s.batMin)}`:''}
async function poll(){try{ST=await J('/api/state?train='+(TAB=='train'?1:0));
  $('#hName').textContent=ST.name;
  $('#hNet').textContent=`${{connecting:'подключение…',sta:'Wi-Fi '+ST.rssi+' дБм',ap:'своя точка',off:'Wi-Fi выкл'}[ST.wifi]} · ${ST.ip} · v${ST.ver}${ST.bat?` · 🔋 ${ST.batPct}% ${ST.batV} В${batEta(ST)}`:''}${ST.otaPending?' · прошивка не подтверждена':''}${ST.imu?'':' · ДАТЧИК НЕ НАЙДЕН'}`;
  const h=$('#hSt');h.textContent=STN[ST.st]||ST.st;h.className='pill '+ST.st;
  if(!SP)await loadSpells();
  if(ST.seq&&ST.seq!=lastSeq){lastSeq=ST.seq;if(TAB=='train')loadAttempt();else att=null}}catch(e){$('#hSt').textContent='нет связи'}}

// ---------- заклинания ----------
async function loadSpells(){SP=await J('/api/spells');renderSpells();fillRec()}
function renderSpells(){if(!SP)return;$('#spellList').innerHTML=SP.list.map(s=>{const n=s.t.filter(x=>x).length;
  return `<div class="card" data-s="${s.i}">
  <div class="row"><span class="num">${s.i?s.i:'∅'}</span><input type="text" class="f-name" value="${esc(s.name)}" maxlength="30" style="flex:1;min-width:140px">
   <label class="small"><input type="checkbox" class="f-en" ${s.en?'checked':''}> вкл</label></div>
  ${s.i?`<div class="row" style="margin-top:6px"><label class="small">ИК-коды <input type="text" class="f-codes" value="${s.codes.join(', ')}" style="width:230px"></label>
   <label class="small">Порог <input type="number" class="f-thr" value="${s.thr||''}" placeholder="${SP.defThr||'нет'}"></label>
   <label class="small">Кончик <select class="f-lumos"><option value="0" ${!s.lumos?'selected':''}>—</option><option value="1" ${s.lumos==1?'selected':''}>зажигает (Люмос)</option><option value="2" ${s.lumos==2?'selected':''}>гасит</option></select></label></div>`
   :`<div class="mut small" style="margin-top:4px">Сюда — бег, тряска, взять/положить палочку. Если ближе всего «шум» — отказ.</div>`}
  <div style="margin-top:6px">${s.t.map((d,t)=>d?`<span class="chip">#${t+1} ${(d/1000).toFixed(2)} с<button data-v="${t}">смотреть</button><button data-d="${t}">✕</button></span>`
   :`<span class="chip empty">#${t+1} пусто</span>`).join('')}</div>
  <div class="row" style="margin-top:6px"><button class="pri f-save">Сохранить</button><button class="f-all" ${n?'':'disabled'}>Показать все (${n})</button><span class="sp"></span><button class="danger f-clear" ${n?'':'disabled'}>Очистить</button></div></div>`}).join('');
  $$('#spellList .card').forEach(el=>{const s=+el.dataset.s;
    el.querySelector('.f-save').onclick=async()=>{const d={s,name:el.querySelector('.f-name').value,en:el.querySelector('.f-en').checked?1:0};
      if(s){d.codes=el.querySelector('.f-codes').value;d.thr=el.querySelector('.f-thr').value||0;d.lumos=el.querySelector('.f-lumos').value}
      const r=await P('/api/spell',d);toast(r.ok?'сохранено':r.err);loadSpells()};
    el.querySelector('.f-clear').onclick=async()=>{if(!confirm(`Удалить ВСЕ эталоны «${SP.list[s].name}»?`))return;await P('/api/clear',{s});tplCache={};loadSpells()};
    el.querySelector('.f-all').onclick=()=>showAll(s);
    el.querySelectorAll('[data-v]').forEach(b=>b.onclick=()=>showTpl(s,+b.dataset.v));
    el.querySelectorAll('[data-d]').forEach(b=>b.onclick=async()=>{if(!confirm(`Удалить эталон #${+b.dataset.d+1}?`))return;await P('/api/deltpl',{s,t:b.dataset.d});tplCache={};loadSpells()})})}
async function showTpl(s,t){const d=await tplData(s,t);$('#viewTitle').textContent=`${SP.list[s].name} · эталон #${t+1} · ${(d.dur/1000).toFixed(2)} с`;
  drawSet(VS,$('#svTw'),$('#svAc'),{pts:d.pts},[]);window.scrollTo({top:0,behavior:'smooth'})}
async function showAll(s){const o=[];for(let t=0;t<SP.maxTpl;t++)if(SP.list[s].t[t]){const d=await tplData(s,t);o.push({pts:d.pts,color:`hsl(${t*47%360},80%,65%)`})}
  $('#viewTitle').textContent=`${SP.list[s].name} · все эталоны (${o.length}) — каждый своим цветом`;drawSet(VS,$('#svTw'),$('#svAc'),null,o);window.scrollTo({top:0,behavior:'smooth'})}
async function importBlob(b){const f=new FormData();f.append('f',b,'spells.bin');const r=await J('/api/import',{method:'POST',body:f});
  $('#xMsg').textContent=r.ok?'загружено':r.err;tplCache={};loadSpells()}
$('#impBtn').onclick=()=>{const f=$('#impFile').files[0];if(!f)return toast('выбери файл');if(confirm('Заменить все заклинания и эталоны?'))importBlob(f)};
$('#copyBtn').onclick=async()=>{let h=$('#copyFrom').value.trim();if(!h)return;if(!/^https?:/.test(h))h='http://'+h;
  if(!confirm(`Заменить все заклинания и эталоны данными с ${h}?`))return;
  try{const r=await fetch(h+'/api/export');if(!r.ok)throw 0;importBlob(await r.blob())}catch(e){$('#xMsg').textContent='не достучался до '+h}};

// ---------- настройки ----------
const SCHEMA=[
 ['Палочка',[['wandNo','Номер палочки 1–10 (хост wand-N, нужна перезагрузка)']]],
 ['Wi-Fi',[['ssid','Сеть','text'],['pass','Пароль','text'],['wifiOffAfterCast','Выключать Wi-Fi после первого заклинания','chk'],['wifiSleep','Энергосбережение Wi-Fi','chk'],['irInTraining','Слать ИК во время тренировки','chk'],['txQdBm','Мощность Wi-Fi, ×0,25 дБм (34 = 8,5 … 78 = 19,5 — полная)']]],
 ['Замер и запись жеста',[['stillDps','«Неподвижна»: гироскоп ниже, °/с'],['stillAccMg','«Неподвижна»: ускорение ±, мg'],['stillMs','Держать неподвижно до «готов», мс'],['restDpsX10','«Лежит на столе»: дрожание ниже, °/с ×10 (рука ~58, стол ~3; 0 — не различать)'],['armMs','Ждать начала жеста после «готов», мс'],
   ['startDps','Начало жеста: гироскоп выше, °/с'],['startMg','…или ускорение выше, мg'],['prerollMs','Брать до начала, мс'],['endDps','Конец жеста: гироскоп ниже, °/с'],['endAccMg','Конец жеста: ускорение ниже, мg'],['endStillMs','Конец жеста: замереть на, мс'],
   ['minMs','Короче — «передумал» (отмена), мс'],['maxMs','Окно записи не длиннее, мс'],['winPct','Окно записи: самый длинный эталон × %'],['shakeRevX10','Тряска: разворотов в секунду ×10 (0 — выкл)'],['cooldownMs','Пауза после жеста, мс']]],
 ['Распознавание',[['minAngDeg','Кончик повернулся меньше, ° — не заклинание (дёрг, переложил)'],['defThr','Порог по умолчанию (0 — без порога, решает ближайший; меньше — строже)'],['marginPct','Уверенность: лучший не больше % от второго (100 — выкл)'],['minPeakMg','Сила: пик ускорения меньше, мg — не заклинание (0 — выкл)'],['peakPct','Сила: не меньше % пика эталона (0 — выкл)'],['dtwMode','DTW: 0 — все каналы вместе, 1 — по группам, 2 — каждая ось отдельно (как старая палочка)'],['bandPct','Скорость: попытка быстрее/медленнее эталона до (1 + %/100) раз (100 — от ×0,5 до ×2)'],['wDir','Вес: направление кончика (16 = 1)'],['wAcc','Вес: ускорение'],['wTwist','Вес: проворот']]],
 ['Люмос',[['lumosSec','Гореть, с'],['lumR','Красный 0–255'],['lumG','Зелёный 0–255'],['lumB','Синий 0–255']],'lumos'],
 ['ИК',[['irRepeat','Повторов каждого кода'],['irGapMs','Пауза между кадрами, мс'],['irKHz','Несущая, кГц']]]];
let CFG={};
async function loadSettings(){CFG=await J('/api/settings');$('#setForm').innerHTML=SCHEMA.map(([g,f,t])=>`<div class="card"><h3>${g}</h3><div class="grid">`+
  f.map(([k,l,ty])=>`<span>${l}</span>`+(ty=='chk'?`<input type="checkbox" data-k="${k}" ${CFG[k]?'checked':''}>`:ty=='text'?`<input type="text" data-k="${k}" value="${esc(CFG[k])}">`:`<input type="number" data-k="${k}" value="${CFG[k]}">`)).join('')+
  `</div>${t?`<div style="margin-top:8px"><button data-try="${t}">Попробовать</button></div>`:''}</div>`).join('');
  $$('[data-try]').forEach(b=>b.onclick=()=>{const v=k=>$(`[data-k="${k}"]`).value;const t=b.dataset.try;
    if(t=='lumos')P('/api/test',{what:'led',r:v('lumR'),g:v('lumG'),b:v('lumB'),ms:2000})})}
$('#setSave').onclick=async()=>{const d={};$$('#setForm [data-k]').forEach(i=>d[i.dataset.k]=i.type=='checkbox'?(i.checked?1:0):i.value);
  const r=await P('/api/settings',d);$('#setMsg').textContent=r.ok?(r.reboot?'сохранено — нужна перезагрузка':'сохранено'):'ошибка';SP=null;loadSpells()};
$('#calBtn').onclick=async()=>{const r=await P('/api/calib');$('#calMsg').textContent=r.ok?'ось: '+r.axis.join(', '):r.err};
$('#benchBtn').onclick=async()=>{const r=await P('/api/bench',{n:$('#benchN').value});$('#benchMsg').textContent=`${r.n} эталонов — ${(r.us/1000).toFixed(1)} мс (растяжение ${r.band}%)`};
$('#rebootBtn').onclick=()=>{if(confirm('Перезагрузить?'))P('/api/reboot')};
$('#otaBtn').onclick=()=>{const f=$('#otaFile').files[0];if(!f)return toast('выбери firmware.bin');const fd=new FormData();fd.append('f',f,f.name);
  const x=new XMLHttpRequest();x.open('POST','/api/ota');x.upload.onprogress=e=>$('#otaMsg').textContent=`заливаю ${Math.round(e.loaded*100/e.total)}%`;
  x.onload=()=>{$('#otaMsg').textContent=x.status==200?'залито, палочка перезагружается…':'ошибка: '+x.responseText};x.onerror=()=>$('#otaMsg').textContent='обрыв связи';x.send(fd)};

// ---------- самотест ----------
let lastInt=null;
async function pollDiag(){if(TAB!='diag')return;try{const d=await J('/api/diag');let hz='';if(lastInt)hz=((d.int-lastInt.int)*1000/Math.max(1,d.ms-lastInt.ms)).toFixed(0);lastInt=d;
  const f=a=>a.join(' · ');
  $('#diagT').innerHTML=[['Найден',d.imu?`<span class="okc">${d.model}, 0x${d.addr.toString(16)}</span>`:`<span class="badc">нет</span> (id 0x${d.id.toString(16)})`],['Адреса на шине I2C',d.scan||'пусто'],
   ['Частота опроса',d.rate+' Гц (должно быть ~200)'],['Ошибок чтения',d.err],['INT1 (GPIO3)',hz?(hz>150?`<span class="okc">${hz} Гц</span>`:`<span class="badc">${hz} Гц — провод INT1?</span>`):'…'],
   ['Гироскоп, °/с',f(d.g)],['Ускорение, g',f(d.a)],['Смещение нуля, °/с',f(d.bias)],['Ось палочки',f(d.axis)]].map(([a,b])=>`<tr><td class="mut">${a}</td><td>${b}</td></tr>`).join('')}catch(e){}}
$$('[data-test]').forEach(b=>b.onclick=()=>P('/api/test',{what:b.dataset.test}));
$('#irBtn').onclick=()=>P('/api/test',{what:'ir',code:$('#irCode').value}).then(()=>toast('послано'));

function redrawAll(){[V,VL,VS].forEach(v=>v.draw&&v.draw());if(TAB=='train')renderAttempt()}
addEventListener('resize',redrawAll);
drawSet(V,$('#cvTw'),$('#cvAc'),null,[]);drawSet(VS,$('#svTw'),$('#svAc'),null,[]);drawLive();
poll();setInterval(poll,300);setInterval(pollLive,200);setInterval(pollDiag,500);
</script></body></html>
)HTMLPAGE";
