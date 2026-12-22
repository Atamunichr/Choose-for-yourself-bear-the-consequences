'use strict';
const $=id=>document.getElementById(id);
const PAGE=document.body.dataset.page,ARCHIVES=location.pathname==='/archives';
const SIM=location.pathname.replace(/\/+$/,'')==='/sim'||location.search==='?sim=1';
const text=(id,t)=>{if($(id).textContent!==String(t))$(id).textContent=t};
let toastTimer;
function toast(message){
  if($('lib').open){text('compareMsg',message);return}
  text('toast',message);$('toast').hidden=false;
  clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').hidden=true,3800);
}
async function request(url,data,timeout=3000){
  const ctl=new AbortController(),timer=setTimeout(()=>ctl.abort(),timeout);
  try {
    const opts={signal:ctl.signal,cache:'no-store'};
    if(data)Object.assign(opts,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});
    if(PAGE&&data)opts.headers['X-LK-Page']=PAGE;
    const res=await fetch(ARCHIVES?'/archives'+url:url,opts),body=await res.json();
    if(!res.ok)throw new Error(body.error||'服务不可用');
    return body;
  } finally {clearTimeout(timer)}
}
let linkState='offline';
let mode='mix', owner=null, generation=0, sequence=0, arming=false, latched=false;
let gameActive=false,lastPad=null,btnStop=false,btnClear=false,inFlight=false;
let stationState=null,preview=false,needsNeutral=true;
const held=new Set(),blocked=new Set();
const vector=(vx=0,vy=0,wz=0)=>({vx,vy,wz});
const keycaps=Array.from(document.querySelectorAll('kbd'));
const codes=new Set(keycaps.map(k=>k.dataset.key));
function clearKeys(){
  for(const code of held)blocked.add(code);
  held.clear();
}
function release(force=false){
  clearKeys();needsNeutral=true;
  if(!SIM && !ARCHIVES && (owner||arming||(force&&stationState?.live))){
    try{navigator.sendBeacon('/api/stop')}catch{}
  }
  owner=null;arming=false;generation++;
  renderState();
}
function stop(){
  latched=true;release(true);
  text('estop','■　急停已锁定');
}
function resume(){
  latched=false;release();text('estop','■　急停 STOP');
}
function renderState(){
  const live=stationState?.live;
  const problem=stationState?.problem;
  const label=SIM?'本地仿真':!stationState?'未连接':!live?'离线预览':problem||
    (owner?'已接管 · 手动':stationState.armed?'底盘已占用':'底盘在线 · 只读');
  text('conn',latched?'急停已锁定':linkState==='connecting'?'正在连接 · 请留意启动窗口':
    linkState==='closing'?'正在断开…':ARCHIVES?'离线存档':label);
  $('resume').hidden=!latched;$('take').hidden=latched||SIM;
  $('take').disabled=!live||(PAGE&&linkState!=='online')||!!problem||arming||preview||(!owner&&stationState?.armed);
  text('take',!live?'离线 · 无实车控制':owner?'退出接管':arming?'正在检查…':'接管实车');
}
function choose(next){
  release();mode=next;gameActive=false;
  for(const b of $('modes').children)b.classList.toggle('active',b.dataset.mode===mode);
  $('keys').hidden=mode==='pad';$('sticks').hidden=$('mixsetting').hidden=mode==='keys';
}
for(const b of $('modes').children)b.onclick=()=>choose(b.dataset.mode);
$('estop').onclick=stop;$('resume').onclick=resume;
window.addEventListener('keydown',e=>{
  if(e.code==='Space' && (!$('lib').open||owner)){
    e.preventDefault();if(!e.repeat){held.add('Space');stop()}return;
  }
  if(!codes.has(e.code)||$('connectDialog').open||$('lib').open||mode==='pad'||e.ctrlKey||e.altKey||e.metaKey)return;
  e.preventDefault();
  if(!e.repeat&&!blocked.has(e.code)&&!gameActive)held.add(e.code);
});
window.addEventListener('keyup',e=>{held.delete(e.code);blocked.delete(e.code)});
function away(){release();blocked.clear()}
window.addEventListener('blur',away);
window.addEventListener('pagehide',away);
document.addEventListener('visibilitychange',()=>{if(document.hidden)away()});
window.addEventListener('gamepaddisconnected',()=>{if(mode!=='keys')away()});

function readInput(){
  let gp=mode==='keys'?null:getGamepad();
  if(lastPad!==null && (!gp||gp.index!==lastPad)&&mode!=='keys')release();
  lastPad=gp?.index??null;
  const axes=gp?.axes||[],buttons=gp?.buttons||[];
  const face=[0,1,2,3].some(i=>buttons[i]?.pressed);
  const clear=[4,5,6,7].some(i=>buttons[i]?.pressed);
  if(face&&!btnStop)stop();
  if(clear&&!btnClear&&!face&&latched)resume();
  btnStop=face;btnClear=clear;
  const l=leftVectorFromAxes(axes[0]||0,-(axes[1]||0),.18);
  const r=rightVectorFromAxes(axes[2]||0,-(axes[3]||0),.18);
  gameActive=!!(l||r);
  for(const [i,id] of [[0,'pad-left'],[2,'pad-right']]){
    const el=$(id),d=el.clientWidth*.26;
    el.firstChild.style.transform='translate('+d*(axes[i]||0)+'px,'+d*(axes[i+1]||0)+'px)';
  }
  if(gameActive)clearKeys();
  const down=(...keys)=>Number(keys.some(k=>held.has(k)));
  let v;
  if(gameActive)v=vector((l?.vx||0)+(r?.vx||0),r?.vy||0,l?.wz||0);
  else if(mode==='pad')v=vector();
  else v=vector(down('KeyW','ArrowUp')-down('KeyS','ArrowDown'),
    down('ArrowLeft')-down('ArrowRight'),down('KeyA')-down('KeyD'));
  const scale=Math.max(1,Math.hypot(v.vx,v.vy));
  v.vx/=scale;v.vy/=scale;
  const busy=gameActive||held.size>0||face;
  if(!busy)needsNeutral=false;
  for(const key of keycaps)key.classList.toggle('on',held.has(key.dataset.key)||(latched&&key.id==='space'));
  $('keys').classList.toggle('hot',!gameActive&&held.size>0);
  $('sticks').classList.toggle('hot',gameActive);
  text('source',gameActive?'手柄优先':held.size?'键盘输入':'等待输入');
  text('padinfo',mode==='keys'?'仅键盘':gp?'手柄已连接':'未检测到手柄');
  return {v,busy,gp};
}
$('take').onclick=async()=>{
  if(owner){release();return}
  if($('take').disabled||!document.hasFocus()||latched)return;
  const state=readInput();
  if(state.busy||latched)return toast('请松开按键，让两个摇杆回中');
  if(mode==='pad'&&!state.gp)return toast('请先连接手柄');
  arming=true;const gen=++generation;renderState();
  try{
    const reply=await request('/api/arm',{},400);
    if(gen!==generation||!document.hasFocus()||latched||readInput().busy){release(true);return}
    owner=reply.owner;sequence=0;generation++;
  } catch(e){toast(e.message)}
  finally{arming=false;renderState()}
};
async function pollStatus(){
  const gen=generation,t=performance.now();
  try{
    const s=await request('/api/status',null,700);
    if(gen!==generation)return;
    stationState=s;
    if(owner&&(!s.armed||s.problem||!s.live))release();
    text('battery',s.battery?'电池 '+(s.battery/1000).toFixed(2)+' V¹':'电池 —');
    $('battery').title='按毫伏换算，待校准。原值 '+(s.battery??'—')+' · 超声原值 '+(s.sonar_raw??'—');
    text('latency',s.live?'往返 '+Math.round(performance.now()-t)+' ms':'本地数据');
  } catch{
    stationState=null;release();text('battery','电池 —');text('latency','延迟 —');
  } finally{renderState();setTimeout(pollStatus,600)}
}
function settings(){
  MAX_LINEAR=Number($('max-linear').value);MAX_ANGULAR=Number($('max-angular').value);
  leftMix=Number($('left-mix').value)/100;
  text('linear-val',MAX_LINEAR.toFixed(2)+' m/s');text('angular-val',MAX_ANGULAR.toFixed(2)+' rad/s');
  text('mix-val',Math.round(leftMix*100)+'%');
}
if(SIM){
  document.body.classList.add('sim');$('simulator').hidden=false;$('map').hidden=true;
  $('library').hidden=true;$('reset').onclick=simReset;
  $('max-linear').max=.5;$('max-angular').max=2;simReset();renderState();
}else pollStatus();
$('settings').oninput=settings;settings();
let lastTick=performance.now();
async function tick(){
  let {v}=readInput();
  if(owningUnsafe())release();
  if(latched||needsNeutral||document.hidden||preview||$('lib').open)v=vector();
  const lin=Math.hypot(v.vx,v.vy)*MAX_LINEAR,ang=v.wz*MAX_ANGULAR;
  text('intent',(!SIM&&!owner?'输入预览':'指令')+'　'+lin.toFixed(2)+' m/s　'+ang.toFixed(2)+' rad/s');
  if(SIM){
    let now=performance.now();simStep(v,Math.min(.1,(now-lastTick)/1000));lastTick=now;simRender();
    text('speed',lin.toFixed(2)+' m/s');text('turn',ang.toFixed(2)+' rad/s');
    text('xy',sim.x.toFixed(2)+' / '+sim.y.toFixed(2));text('yaw',simHeadingDeg()+'°');return;
  }
  if(!owner||inFlight)return;
  const current=owner;inFlight=true;
  try{await request('/api/cmd',{owner,seq:++sequence,...v,max_linear:MAX_LINEAR,max_angular:MAX_ANGULAR},400)}
  catch{if(owner===current)release()}
  finally{inFlight=false}
}
function owningUnsafe(){return owner&&(!document.hasFocus()||document.hidden||preview||$('lib').open)}
setInterval(tick,50);tick();

// The step launcher only queries this PC. Connecting always requires an explicit POST.
$('home').hidden=!(SIM||ARCHIVES);
$('home').onclick=()=>location.assign('/');
$('practice').onclick=()=>location.assign('/sim');
$('archives').onclick=()=>location.assign('/archives');
if(PAGE&&!SIM&&!ARCHIVES){
  const dialog=$('connectDialog'),link=$('link');
  let shownMessage='',busy=false;
  function updateLink(info){
    if(info.page!==PAGE){location.reload();return}
    linkState=info.state;
    link.hidden=false;
    link.disabled=busy||linkState==='closing';
    text('link',({offline:'连接小车',connecting:'取消连接',online:'断开连接',closing:'正在断开…'})[linkState]);
    $('practice').hidden=$('archives').hidden=linkState!=='offline';
    if(linkState!=='offline')dialog.close();
    if(info.message&&shownMessage!==info.message)toast(info.message);
    shownMessage=info.message;
    renderState();
  }
  async function change(path,data){
    if(busy)return;
    busy=true;link.disabled=true;release();
    try{updateLink(await request(path,data))}
    catch(e){toast(e.message)}
    finally{busy=false;link.disabled=linkState==='closing'}
  }
  link.onclick=()=>{
    if(linkState==='offline'){
      release();dialog.querySelector('[value=reuse]').checked=true;dialog.showModal();
    }else{
      release();
      if(linkState==='connecting'||confirm('请确认车辆已停稳。结束实车会话并返回离线驾驶台？'))change('/api/disconnect',{});
    }
  };
  $('cancelLink').onclick=()=>dialog.close();
  $('confirmLink').onclick=()=>{
    if(!dialog.open||linkState!=='offline')return;
    const mode=dialog.querySelector('input:checked').value;
    dialog.close();change('/api/connect',{mode});
  };
  async function watch(){
    try{const info=await request('/api/link');if(!busy)updateLink(info)}
    catch{link.disabled=true}
    setTimeout(watch,700);
  }
  watch();
}
