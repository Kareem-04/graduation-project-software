/**
 * @file   BridgeWebPage.hpp
 * @brief  The control panel page (one file, no external resources: it works offline on the robot's WiFi).
 */
#pragma once

#include <Arduino.h>

static const char BRIDGE_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>SAAR Control</title>
<style>
:root{color-scheme:light dark;--bg:light-dark(#eef1f4,#0f1215);--panel:light-dark(#fff,#181c21);--ink:light-dark(#11161b,#e6ebf0);
--muted:light-dark(#5b6670,#8d98a3);--line:light-dark(#d6dce2,#2a3139);--acc:#1f7ae0;--ok:#16a34a;--warn:#d97706;--bad:#dc2626}
*{box-sizing:border-box;min-width:0}body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.45 system-ui,Segoe UI,Roboto,sans-serif}
header{position:sticky;top:0;z-index:2;background:var(--panel);border-bottom:1px solid var(--line);padding:10px 16px;display:flex;flex-wrap:wrap;gap:8px 14px;align-items:center}
h1{font-size:18px;margin:0 8px 0 0}h2{font-size:15px;margin:0 0 10px}
.tag{font-size:12px;font-weight:600;padding:3px 9px;border-radius:99px;border:1px solid var(--line);white-space:nowrap}
.tag.ok{background:var(--ok);color:#fff;border-color:var(--ok)}.tag.bad{background:var(--bad);color:#fff;border-color:var(--bad)}.tag.warn{background:var(--warn);color:#fff;border-color:var(--warn)}
button{font:inherit;font-size:14px;padding:7px 12px;border-radius:8px;border:1px solid var(--line);background:var(--panel);color:var(--ink);cursor:pointer;min-height:36px}
button:hover{border-color:var(--acc)}button.pri{background:var(--acc);border-color:var(--acc);color:#fff}
button.kill{background:var(--bad);border-color:var(--bad);color:#fff;font-weight:700;padding:8px 22px;margin-left:auto}
main{padding:14px 16px;display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,380px),1fr));gap:14px;max-width:1400px;margin:0 auto}
section{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:14px}
.big{display:grid;grid-template-columns:repeat(auto-fit,minmax(7em,1fr));gap:10px}
.big div{border:1px solid var(--line);border-radius:10px;padding:8px 10px}.big b{display:block;font-size:22px;font-variant-numeric:tabular-nums}
.big span{font-size:12px;color:var(--muted)}
table{border-collapse:collapse;width:100%;font-size:14px}th,td{padding:5px 6px;border-bottom:1px solid var(--line);text-align:left}
td.n{text-align:right;font-variant-numeric:tabular-nums;white-space:nowrap}th{font-size:12px;color:var(--muted);font-weight:600}
input,select{font:inherit;font-size:16px;width:100%;padding:5px 7px;border-radius:7px;border:1px solid var(--line);background:var(--bg);color:var(--ink)}
.row{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px}.muted{color:var(--muted);font-size:13px}
canvas{width:100%;height:260px;display:block;border:1px solid var(--line);border-radius:10px;background:var(--bg)}
#log{height:220px;overflow:auto;font:12px/1.4 ui-monospace,Consolas,monospace;background:var(--bg);border:1px solid var(--line);border-radius:8px;padding:8px;white-space:pre-wrap}
.wide{grid-column:1/-1}.scroll{overflow-x:auto}
.ck{font-weight:700;width:1.6em}.ck.y{color:var(--ok)}.ck.n{color:var(--bad)}
.bar{display:grid;grid-template-columns:5.5em minmax(0,1fr) minmax(4.5em,auto);gap:8px;align-items:center;margin:6px 0;font-size:13px}
.bar i{display:block;height:14px;border-radius:7px;background:var(--line);position:relative;overflow:hidden}
.bar i b{position:absolute;top:0;bottom:0;left:0;background:var(--acc)}.bar i s{position:absolute;top:0;bottom:0;left:50%;width:1px;background:var(--muted)}
.bar span:last-child{text-align:right;font-variant-numeric:tabular-nums}
</style></head><body>
<header><h1>SAAR control</h1><span class="tag" id="mode">-</span><span class="tag" id="state">-</span>
<span class="tag" id="rx">radio</span><span class="tag" id="can">CAN</span><span class="muted" id="conn">connecting...</span>
<button onclick="cmd('mode single')">Single</button><button onclick="cmd('mode chain')">Chain</button>
<button class="kill" onclick="cmd('k')">KILL</button></header>
<main>
<section><h2>Body</h2><div class="big">
<div><span>pitch (set)</span><b id="bp">-</b><span id="bps">-</span></div><div><span>pitch rate</span><b id="bq">-</b><span>deg/s</span></div>
<div><span>yaw rate</span><b id="br">-</b><span>deg/s</span></div><div><span>heading (drifts)</span><b id="bh">-</b><span><a href="#" onclick="cmd('heading 0');return false">reset</a></span></div>
<div><span>collective</span><b id="ot">-</b><span>throttle</span></div><div><span>thrust shift</span><b id="os">-</b><span>front -, rear +</span></div>
<div><span>yaw command</span><b id="oy">-</b><span>servo units</span></div></div>
<p class="muted">Position: not measured (needs a flow / distance sensor or motion capture). Roll of the tube about a straight line: not observable (free swivels).</p></section>
<section><h2>Arming checklist</h2><p id="aw" style="font-weight:600;margin:0 0 8px">-</p>
<div class="scroll"><table><tbody id="ac"></tbody></table></div>
<p class="muted">Arm: throttle low + yaw fully right for 1 s, let go between tries. Each module must be ready: gyro calibrated (still ~1 s after power-up), getting the bridge's commands, under 25 deg of roll and pitch.</p></section>
<section><h2>Trims (drift)</h2><div class="big">
<div><span>pitch trim</span><b id="tpv">-</b><span>+ = nose down</span></div><div><span>roll trim</span><b id="trv">-</b><span>+ = right side down</span></div></div>
<div class="row"><button onclick="cmd('trim p -0.25')">drifts forward: pitch -0.25°</button><button onclick="cmd('trim p 0.25')">drifts back: pitch +0.25°</button></div>
<div class="row"><button onclick="cmd('trim r 0.25')">drifts left: roll +0.25°</button><button onclick="cmd('trim r -0.25')">drifts right: roll -0.25°</button></div>
<div class="row"><button onclick="cmd('trim 0')">zero both</button><button class="pri" onclick="cmd('save')">save (disarmed)</button></div>
<p class="muted">The buttons work while flying. 1° of tilt is about 0.17 m/s² of drift. Calibrate each module's level first (Module settings: level cal). Save after landing: it also saves the chain loops.</p></section>
<section><h2>Flight recorder</h2><p id="rs" style="font-weight:600;margin:0 0 8px">-</p><div id="rf"></div>
<p class="muted">Every flight at 50 Hz, from arming to 2 s after the disarm, written to the bridge's flash after landing (arming waits a few seconds for that). The last two flights stay, also after power off. The CSV starts with the settings and a summary as # lines.</p></section>
<section><h2>Radio</h2><div id="rc"></div></section>
<section><h2>Shape</h2><canvas id="cv"></canvas><p class="muted" id="sj">-</p></section>
<section class="wide"><h2>Modules</h2><div class="scroll"><table><thead><tr><th>unit</th><th>end</th><th>state</th><th>pitch</th><th>roll</th><th>pitch rate</th><th>yaw rate</th><th>frames/s</th><th>ESC L / R us</th><th>servo L / R us</th></tr></thead><tbody id="ut"></tbody></table></div></section>
<section><h2>Chain loops</h2><div class="scroll"><table><tbody id="cs"></tbody></table></div>
<div class="row"><button onclick="cmd('set pitch '+(S.set.pitch?0:1))" id="tp">pitch loop</button><button onclick="cmd('set yaw '+(S.set.yaw?0:1))" id="ty">yaw loop</button><button onclick="cmd('set yrev '+(S.set.yrev?0:1))" id="tyr">yaw output</button>
<button onclick="cmd('swap')">swap front/rear</button><button onclick="cmd('defaults')">defaults</button><button class="pri" onclick="cmd('save')">save</button></div>
<p class="muted" id="lay">-</p></section>
<section><h2>Joint servos</h2><div class="scroll"><table><tbody id="js"></tbody></table></div>
<div class="row"><button onclick="cmd('joint rc '+(S.jrc?'off':'on'))" id="jrc">source</button><button class="pri" onclick="cmd('joint save')">save joints</button></div><p class="muted">RC source: servos 1-3 (GPIO 2, 3, 4) follow CH5, servos 4-6 (GPIO 5, 6, 7) follow CH6. Console source: each set field moves its joint at once. Switching and setting are refused while armed; save keeps the pulses and the source.</p></section>
<section class="wide"><h2>Module settings (over CAN)</h2><div class="scroll"><table><thead><tr><th>setting</th><th id="mh0">unit</th><th></th><th id="mh1">unit</th><th></th></tr></thead><tbody id="ms"></tbody></table></div>
<div class="row" id="mb"></div><p class="muted" id="mr">-</p></section>
<section><h2>Shape setup</h2><div class="scroll"><table><thead><tr><th>servo</th><th>joint</th><th>axis</th><th>straight us</th><th>deg/us</th><th></th></tr></thead><tbody id="ss"></tbody></table></div>
<div class="row"><input id="len" style="width:7em" placeholder="link m"><button onclick="cmd('shape len '+$('len').value)">set link length</button><button class="pri" onclick="cmd('shape save')">save shape</button></div></section>
<section><h2>Console</h2><div id="log"></div><div class="row"><input id="cl" placeholder="command, e.g. g, m 1 refresh, set pp 0.002" onkeydown="if(event.key==='Enter')send()"><button onclick="send()">send</button></div></section>
</main>
<script>
const $=id=>document.getElementById(id);let S=null,logSeq=0,built=false;
const CK=[['thr','collective cap'],['diff','max thrust shift'],['ion','loops on above'],['mp','full stick pitch deg'],['mr','full stick roll deg'],['my','full stick yaw deg/s'],['pa','pitch angle P'],['pr','max pitch rate'],['pp','pitch rate P'],['pi','pitch rate I'],['pd','pitch rate D'],['pil','pitch I limit'],['pout','pitch out limit'],['yp','yaw rate P'],['yi','yaw rate I'],['yd','yaw rate D'],['yil','yaw I limit'],['yout','yaw out limit']];
const MK=[['rp','roll rate P'],['ri','roll rate I'],['rd','roll rate D'],['ra','roll angle P'],['pp','pitch rate P'],['pi','pitch rate I'],['pd','pitch rate D'],['pa','pitch angle P'],['yp','yaw rate P'],['yi','yaw rate I'],['yd','yaw rate D'],['ya','heading P'],['tl','servo trim left us'],['tr','servo trim right us'],['lr','level roll deg (ro)'],['lp','level pitch deg (ro)']];
function cmd(l){fetch('/api/cmd',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:'line='+encodeURIComponent(l)})}
function send(){const v=$('cl').value.trim();if(v){cmd(v);$('cl').value=''}}
function f(v,d){return (v===null||v===undefined||isNaN(v))?'-':(+v).toFixed(d)}
function tag(el,t,c){el.textContent=t;el.className='tag '+(c||'')}
function build(){
 $('cs').innerHTML=CK.map(([k,n])=>`<tr><td>${n} <span class="muted">${k}</span></td><td class="n" id="cv_${k}">-</td><td><input id="ci_${k}" inputmode="decimal"></td><td><button onclick="cmd('set ${k} '+$('ci_${k}').value)">set</button></td></tr>`).join('');
 $('js').innerHTML=S.joints.map((v,i)=>`<tr><td>servo ${i+1}</td><td class="n" id="jv${i}">-</td><td><input id="ji${i}" inputmode="numeric" placeholder="800-2200"></td><td><button onclick="cmd('joint ${i+1} '+$('ji${i}').value)">set</button></td></tr>`).join('')||'<tr><td>no joint servos on this board</td></tr>';
 $('ms').innerHTML=MK.map(([k,n],i)=>`<tr><td>${n} <span class="muted">${k}</span></td>`+S.units.map((u,j)=>`<td class="n" id="mv${j}_${i}">?</td><td>${i<14?`<input id="mi${j}_${i}" inputmode="decimal" style="width:6.5em"> <button onclick="cmd('m ${u.id} set ${k} '+$('mi${j}_${i}').value)">set</button>`:''}</td>`).join('')+'</tr>').join('');
 $('mb').innerHTML=S.units.map(u=>`<span class="muted">unit ${u.id}:</span><button onclick="cmd('m ${u.id} refresh')">read all</button><button onclick="cmd('m ${u.id} level')">level cal</button><button onclick="cmd('m ${u.id} gyro')">gyro cal</button><button onclick="cmd('m ${u.id} defaults')">defaults</button><button class="pri" onclick="cmd('m ${u.id} save')">save</button>`).join('');
 $('ss').innerHTML=S.shape.map.map((m,i)=>`<tr><td>${i+1}</td><td><input id="sj${i}" value="${m[0]}" style="width:4em"></td><td><select id="sa${i}"><option value="y"${m[1]?'':' selected'}>yaw</option><option value="p"${m[1]?' selected':''}>pitch</option></select></td><td><input id="sc${i}" value="${m[2]}" style="width:6em"></td><td><input id="sd${i}" value="${m[3]}" style="width:6em"></td><td><button onclick="cmd('shape servo ${i+1} '+$('sj${i}').value+' '+$('sa${i}').value+' '+$('sc${i}').value+' '+$('sd${i}').value)">set</button></td></tr>`).join('');
 $('len').value=S.shape.len;S.units.forEach((u,j)=>{$('mh'+j).textContent='unit '+u.id;cmd('m '+u.id+' refresh')});built=true}
function render(){
 if(!built)build();
 tag($('mode'),S.mode.toUpperCase(),'');tag($('state'),S.state,S.state==='ARMED'?'bad':(S.state==='ARMING'?'warn':''));
 const R=S.rx,RN=['CH1 roll','CH2 pitch','CH3 thr','CH4 yaw','CH5','CH6'];
 // Why a channel is not live: no edges at all, edges out of 800-2200 us, or pulses that stopped
 const chWhy=i=>R.live[i]?'':(!R.raw[i]?'no pulses':((R.raw[i]<800||R.raw[i]>2200)?'bad pulses, raw '+R.raw[i]+' us':'stopped, last '+R.ch[i]+' us'));
 const miss=[0,1,2,3].filter(i=>!R.live[i]).map(i=>'CH'+(i+1)+' '+chWhy(i)).join(', ');
 tag($('rx'),R.ok?'radio ok':'radio LOST'+(miss?': '+miss:''),R.ok?'ok':'bad');tag($('can'),'CAN '+S.can.st+(S.can.tec>=128?' no ack':''),S.can.st==='RUNNING'&&S.can.tec<128?'ok':'bad');
 const A=S.arm,ok=(c,t,d)=>`<tr><td class="ck ${c?'y':'n'}">${c?'&#10003;':'&#10007;'}</td><td>${t}</td><td class="muted">${d||''}</td></tr>`;
 $('aw').textContent=S.state==='ARMED'?'ARMED':(A.why?A.why:'ready: the arm gesture would arm now');$('aw').style.color=A.why&&S.state!=='ARMED'?'var(--bad)':'var(--ok)';
 $('ac').innerHTML=ok(A.chain,'chain mode','header: Chain button')+ok(A.radio,'radio',!R.ok?'stick channel missing: '+miss:(A.radio?'CH1-CH4 pulsing, not in failsafe':'receiver failsafe: CH3 '+A.thrUs+' us, below 975'))+ok(A.thrLow,'throttle low','CH3 '+A.thrUs+' us, below 1100')
  +ok(A.gesture,'arm gesture now','yaw '+A.yawUs+' us, above 1800 with throttle low')
  +S.units.map(u=>ok(u.fl!=='LOST','unit '+u.id+' on the bus',u.fps+' frames/s')+ok(u.blk==='ready'||u.blk==='armed','unit '+u.id+' ready',u.blk+(u.md!=='-'?' | '+u.md+' mode, loop '+u.loop+' Hz, gyro '+(u.gyro?'ok':'NOT calibrated'):''))).join('');
 // A channel that is not pulsing keeps its last width: grey bar, red reason instead of the number
 $('rc').innerHTML=R.ch.map((v,i)=>`<div class="bar"><span>${RN[i]}</span><i><s></s><b style="width:${v?Math.max(0,Math.min(100,(v-1000)/10)):0}%${R.live[i]?'':';background:var(--muted)'}"></b></i><span${R.live[i]?'':' style="color:var(--bad)"'}>${R.live[i]?v+' us':chWhy(i)}</span></div>`).join('')
  +(R.ok?'':`<p class="muted" style="color:var(--bad)">Radio lost: all of CH1-CH4 must pulse. Missing: ${miss}. Check that wire from the receiver to the S3.</p>`);
 const b=S.body;$('bp').textContent=b.ok?f(b.p,1)+'°':'-';$('bps').textContent='set '+f(b.ps,1)+'°';$('bq').textContent=f(b.q,1);$('br').textContent=f(b.r,1);$('bh').textContent=b.ok?f(b.h,0)+'°':'-';
 $('ot').textContent=f(S.out.thr,2);$('os').textContent=f(S.out.shift,3);$('oy').textContent=f(S.out.yaw,2);
 $('ut').innerHTML=S.units.map(u=>`<tr><td>${u.id}</td><td>${u.pos}${u.rev?' (nose back)':''}</td><td><span class="tag ${u.fl==='ARM'?'bad':(u.fl==='RDY'?'ok':(u.fl==='LOST'||u.fl==='FAULT'?'bad':'warn'))}">${u.fl}</span></td><td class="n">${f(u.p,1)}°</td><td class="n">${f(u.rf,2)}°</td><td class="n">${f(u.q,1)}</td><td class="n">${f(u.r,1)}</td><td class="n">${u.fps}</td><td class="n">${u.o[0]?u.o[0]+' / '+u.o[1]:'-'}</td><td class="n">${u.o[0]?u.o[2]+' / '+u.o[3]:'-'}</td></tr>`).join('');
 for(const [k] of CK){const e=$('cv_'+k);if(e)e.textContent=S.set[k]}
 $('tp').textContent='pitch loop: '+(S.set.pitch?'ON':'off');$('ty').textContent='yaw loop: '+(S.set.yaw?'ON':'OFF (no yaw reaction)');$('ty').className=S.set.yaw?'':'pri';$('tyr').textContent='yaw output: '+(S.set.yrev?'REVERSED':'normal');
 $('lay').textContent='front unit '+S.set.front+', rear unit '+S.set.rear;
 $('tpv').textContent=(S.set.pt>=0?'+':'')+f(S.set.pt,2)+'°';$('trv').textContent=(S.set.rt>=0?'+':'')+f(S.set.rt,2)+'°';
 renderRec();
 S.joints.forEach((v,i)=>{const e=$('jv'+i);if(e)e.textContent=v+' us'+(S.jrc?(i<3?' ← CH5':' ← CH6'):'')});
 $('jrc').textContent='source: '+(S.jrc?'RC (CH5 / CH6)':'console');$('jrc').className=S.jrc?'pri':'';
 S.units.forEach((u,j)=>MK.forEach((m,i)=>{const e=$('mv'+j+'_'+i);if(e)e.textContent=(u.pm>>i)&1?(+u.par[i]).toPrecision(4):'?'}));
 $('mr').textContent=S.units.map(u=>'unit '+u.id+': '+(u.rep||'-')).join('   |   ');
 $('sj').textContent=S.shape.jy.map((y,i)=>i?`joint ${i}: yaw ${f(y,1)}°, pitch ${f(S.shape.jp[i],1)}°`:'').filter(x=>x).join('  ')+'  (from the servo pulses)';
 draw()}
function sg(v,d){return (v>=0?'+':'')+f(v,d)}
// Flight recorder card: state, then each saved flight with its summary and a download link
function renderRec(){
 const R=S.rec;
 $('rs').textContent=R.st==='recording'?`recording: ${f(R.sec,0)} s (buffer ${R.cap} s: longer flights keep the last ${R.cap} s)`
  :(R.st==='saving'?`saving the flight to flash: ${R.pct} % (arming waits)`:`ready, ${R.cap} s buffer`+(R.st==='idle'?'':' ('+R.st+')'));
 const key=JSON.stringify(R.fl);if(key===renderRec.k)return;renderRec.k=key;
 $('rf').innerHTML=R.fl.length?R.fl.map(F=>`<div style="border:1px solid var(--line);border-radius:10px;padding:8px 10px;margin:8px 0">
<div class="row" style="margin:0;align-items:center"><b>Flight #${F.no}</b><span class="muted">${f(F.dur,1)} s, flying ${f(F.fly,1)} s${F.cut?', start cut':''} | ended: ${F.why||'-'}</span>
<a href="/api/rec?f=${F.f}" download><button class="pri">download CSV</button></a></div>
<div class="scroll"><table><tbody>
<tr><td>held pitch target (stick + trim)</td><td class="n">${sg(F.ps,2)}°</td><td class="muted" rowspan="2">if you held it in place, these are the trims it needs${F.fly>=3?` <button onclick="cmd('set pt ${f(F.ps,2)}');cmd('set rt ${f(F.rs,2)}')">use as trims</button>`:''}</td></tr>
<tr><td>held roll target (stick + trim)</td><td class="n">${sg(F.rs,2)}°</td></tr>
<tr><td>body pitch, average</td><td class="n">${sg(F.bp,2)}°</td><td class="muted">far from the target: the pitch loop needs more I</td></tr>
<tr><td>yaw rate, average</td><td class="n">${sg(F.yr,1)} °/s</td><td class="muted">steady turn: rotors not straight (servo trims) or torque imbalance</td></tr>
<tr><td>thrust shift / yaw command, average</td><td class="n">${sg(F.sh,3)} / ${sg(F.yc,2)}</td><td class="muted">steady shift: one end heavier</td></tr>
<tr><td>hover collective</td><td class="n">${f(F.col,2)}</td><td></td></tr>
${F.u.map(u=>`<tr><td>unit ${u.id}: roll / pitch</td><td class="n">${sg(u.ro,2)}° / ${sg(u.p,2)}°</td><td class="muted">servo L ${f(u.sl,0)} R ${f(u.sr,0)} us, ESC L-R ${sg(u.ed,1)} us${u.sl?'':' (no outputs: module firmware too old)'}</td></tr>`).join('')}
</tbody></table></div></div>`).join(''):'<p class="muted">no flights saved yet</p>'}
function draw(){const c=$('cv'),W=c.clientWidth,H=c.clientHeight,d=devicePixelRatio||1;c.width=W*d;c.height=H*d;const g=c.getContext('2d');g.scale(d,d);
 const P=S.shape.pts;if(!P.length)return;const half=W/2,cs=getComputedStyle(document.body),ink=cs.color;
 let m=0.2;for(const p of P)m=Math.max(m,Math.abs(p[0]),Math.abs(p[1]),Math.abs(p[2]));const k=Math.min(half,H)/2/m*0.8;
 g.font='12px system-ui';g.fillStyle=ink;g.fillText('top (nose up)',8,16);g.fillText('side (nose right)',half+8,16);
 const views=[[half/2,H/2,p=>[-p[1],-p[0]]],[half+half/2,H/2,p=>[p[0],-p[2]]]];
 for(const [cx,cy,map] of views){g.strokeStyle='#888';g.setLineDash([3,4]);g.beginPath();g.moveTo(cx-half/2+10,cy);g.lineTo(cx+half/2-10,cy);g.stroke();g.setLineDash([]);
  g.lineWidth=5;g.lineCap='round';P.forEach((p,i)=>{if(!i)return;const a=map(P[i-1]),b=map(p);g.strokeStyle=i===P.length-1?'#1f7ae0':'#16a34a';g.beginPath();g.moveTo(cx+a[0]*k,cy+a[1]*k);g.lineTo(cx+b[0]*k,cy+b[1]*k);g.stroke()});
  g.fillStyle='#dc2626';g.beginPath();g.arc(cx,cy,5,0,7);g.fill();g.fillStyle=ink}
 g.fillText('green = rear link, blue = front link, red = centre of gravity',8,H-8)}
function addLog(l){const e=$('log');e.textContent+=l+'\n';if(e.textContent.length>20000)e.textContent=e.textContent.slice(-15000);e.scrollTop=e.scrollHeight}
async function poll(){try{const r=await fetch('/api/state');S=await r.json();render();$('conn').textContent='live'}catch(e){$('conn').textContent='no connection'}setTimeout(poll,300)}
async function pollLog(){try{const r=await fetch('/api/log?after='+logSeq);const j=await r.json();j.lines.forEach(addLog);logSeq=j.seq}catch(e){}setTimeout(pollLog,1000)}
addEventListener('resize',()=>S&&draw());poll();pollLog();
</script></body></html>)HTML";
