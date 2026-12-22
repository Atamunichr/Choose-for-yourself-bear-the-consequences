'use strict';
if (!SIM) {
const canvas=$('map'),ctx=canvas.getContext('2d'),layers={};
let latest={},shown={},overlay=null,view='follow',zoom=1,pan=[0,0],drag=null,scale=40;
let snapshots=[],tab='manual',compare=null,index=0,historyRequest=0;
const mapCache=new WeakMap();
const fields={walls:'障碍墙体',free:'已知空闲',green:'行驶覆盖',route:'行驶轨迹',cloud:'雷达点云',car:'车身方向',grid:'米制网格'};
for(const [id,title] of Object.entries(fields)){
  let el=document.createElement('label'),box=document.createElement('input');
  box.type='checkbox';box.checked=layers[id]=true;el.append(box,' '+title);$('layers').append(el);
  box.onchange=()=>{layers[id]=box.checked;mapCache.delete(shown);if(overlay)mapCache.delete(overlay);draw()};
}
$('toggleLayers').onclick=()=>$('layers').hidden=!$('layers').hidden;
function world(g,i,j){
  let c=Math.cos(g.yaw),s=Math.sin(g.yaw);
  return [g.x+g.r*(c*i-s*j),g.y+g.r*(s*i+c*j)];
}
function raster(data){
  if(mapCache.has(data))return mapCache.get(data);
  let g=data.grid,raw=atob(data.cells),tile=document.createElement('canvas');
  tile.width=g.w;tile.height=g.h;
  let paint=tile.getContext('2d'),pixels=paint.createImageData(g.w,g.h),a=pixels.data;
  let l=g.w,r=0,t=g.h,b=0;
  for(let k=0;k<raw.length;k++){
    const v=raw.charCodeAt(k);if(!v)continue;
    let i=k%g.w,j=Math.floor(k/g.w);l=Math.min(i,l);r=Math.max(i,r);t=Math.min(j,t);b=Math.max(j,b);
    if(v===1&&layers.walls)a.set([230,241,251,255],4*k);
    if(v===2&&layers.free)a.set([123,147,166,195],4*k);
  }
  if(layers.green)for(const k of data.green)a.set([66,220,148,255],k*4);
  paint.putImageData(pixels,0,0);
  const item={tile,mid:world(g,(l+r)/2,(t+b)/2),w:Math.max(3,(r-l)*g.r),h:Math.max(3,(b-t)*g.r)};
  mapCache.set(data,item);return item;
}
function paintLayer(c,data,alpha=1){
  let g=data.grid;if(!g)return;
  c.save();c.globalAlpha=alpha;c.translate(g.x,g.y);c.rotate(g.yaw);c.scale(g.r,g.r);
  c.imageSmoothingEnabled=false;c.drawImage(raster(data).tile,0,0);c.restore();
}
function fit(w,h,d){
  const a=d.grid?raster(d):{w:10,h:10,mid:[0,0]};
  return [Math.min(w/a.w,h/a.h)*.87,...a.mid]
}
function draw(){
  let w=canvas.clientWidth,h=canvas.clientHeight,ratio=window.devicePixelRatio||1;
  if(!w||!h)return;
  canvas.width=w*ratio;canvas.height=h*ratio;ctx.scale(ratio,ratio);
  let d=shown,p=d.path?.at(-1),[base,x,y]=fit(w-70,h-126,d);
  if(d.located===false&&(!p||!d.grid))p=null;
  if(view!=='global'&&p){x=p[1];y=p[2];base=Math.min(w,h)/9}
  scale=Math.max(.1,base*zoom);
  const angle=view==='heading'&&p?Math.PI/2-p[3]:0;
  ctx.save();ctx.translate(w/2+pan[0],h/2+pan[1]);ctx.scale(scale,-scale);ctx.rotate(angle);ctx.translate(-x,-y);
  if(layers.grid){
    const step=scale<15?5:scale>100?.25:1;
    let reach=(Math.hypot(w,h)+Math.hypot(...pan))/scale;
    for(let axis=0;axis<2;axis++){
      let start=axis?x:y,end=axis?y:x;
      for(let i=Math.floor((start-reach)/step);i*step<start+reach;i++){
        let a=end-reach,b=end+reach,v=i*step;
        ctx.beginPath();ctx.moveTo(axis?v:a,axis?a:v);ctx.lineTo(axis?v:b,axis?b:v);
        ctx.strokeStyle=i%5===0?'#223c54':'#162b40';ctx.lineWidth=1/scale;ctx.stroke();
      }
    }
  }
  paintLayer(ctx,d,overlay?.58:1);
  if(overlay){
    paintLayer(ctx,overlay,.46);
    diffCells(ctx,d,overlay);
  }
  if(d.path?.length&&layers.route){
    ctx.beginPath();
    for(const [i,q] of d.path.entries()){
      let a=d.path[i-1];
      if(!a||a[5]!==q[5]||q[0]-a[0]>1.5)ctx.moveTo(q[1],q[2]);else ctx.lineTo(q[1],q[2]);
    }
    ctx.lineWidth=2.3/scale;ctx.strokeStyle='#00ee9b';ctx.stroke();
    ctx.fillStyle='#fff';ctx.beginPath();ctx.arc(d.path[0][1],d.path[0][2],4/scale,0,7);ctx.fill();
  }
  if(p||d.scan?.length){
    if(p){ctx.translate(p[1],p[2]);ctx.rotate(p[3])}
    if(layers.cloud&&d.scan && (d.located||!p)){
      ctx.fillStyle='#2eedff';
      for(const [u,v] of d.scan){ctx.beginPath();ctx.arc(u,v,2.1/scale,0,7);ctx.fill()}
    }
    if(layers.car){
      ctx.scale(1/scale,1/scale);ctx.fillStyle='#ff9f3c';ctx.strokeStyle='#40240d';ctx.lineWidth=1.6;
      ctx.beginPath();ctx.moveTo(16,0);ctx.lineTo(-11,10);ctx.lineTo(-6,0);ctx.lineTo(-11,-10);ctx.closePath();ctx.fill();ctx.stroke();
    }
  }
  ctx.restore();
  const length=10**Math.floor(Math.log10(110/scale));
  ctx.font='12px system-ui';ctx.fillStyle='#afcee2';ctx.fillText(length+' m',20,h-123);ctx.fillRect(20,h-118,length*scale,2);
  if(!d.grid&&!d.scan?.length){
    ctx.textAlign='center';ctx.font='17px system-ui';ctx.fillText(d.note||'等待地图和雷达',w/2,h/2);ctx.textAlign='left';
  }
  text('xy',p?p[1].toFixed(2)+' / '+p[2].toFixed(2):'—');
  text('yaw',p?((p[3]*180/Math.PI+360)%360).toFixed(1)+'°':'—');
  for(const [id,n,u] of [['turn',d.motion?.[1],'rad/s'],['speed',d.motion?.[0],'m/s'],['area',d.area,'㎡'],['covered',d.visited_m2,'㎡'],['distance',d.distance,'m']])
    text(id,n==null?'—':n.toFixed(2)+' '+u);
  text('notice',[preview?'历史预览 · 禁止接管':'',overlay?'对比 · 新增墙体橙 / 空闲蓝 / 足迹绿':'',d.problem,d.note,d.warning].filter(Boolean).join('　'));
}
function diffCells(c,a,b){
  const g=a.grid,j=b.grid;if(!g||!j)return;
  let v=atob(a.cells),w=atob(b.cells),green=new Set(a.green),next=new Set(b.green);
  for(let k=0;k<w.length;k++){
    let r=w.charCodeAt(k);if(!r)continue;
    const [x,y]=world(j,k%j.w+.5,Math.floor(k/j.w)+.5),dx=x-g.x,dy=y-g.y;
    let u=Math.floor((dx*Math.cos(g.yaw)+dy*Math.sin(g.yaw))/g.r);
    let t=Math.floor((-dx*Math.sin(g.yaw)+dy*Math.cos(g.yaw))/g.r);
    let old=u>=0&&u<g.w&&t>=0&&t<g.h?u+t*g.w:-1;
    if(next.has(k)&&!green.has(old))c.fillStyle='#48ff8f';
    else if(v.charCodeAt(old)!==r)c.fillStyle=r===1?'#ff9a44':'#409dff';
    else continue;
    c.fillRect(x-j.r/2,y-j.r/2,j.r,j.r);
  }
}
function setView(v){view=v;zoom=1;pan=[0,0];for(const b of $('views').children)b.classList.toggle('active',b.dataset.v===v);draw()}
for(const b of $('views').children)b.onclick=()=>setView(b.dataset.v);
$('center').onclick=()=>setView('global');
function magnify(k){zoom=Math.max(.15,Math.min(24,zoom*k));draw()}
$('plus').onclick=()=>magnify(1.25);$('minus').onclick=()=>magnify(.8);
canvas.onwheel=e=>{e.preventDefault();magnify(Math.exp(-.001*e.deltaY))};
canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY]};
canvas.onpointermove=e=>{
  if(!drag)return;
  pan[0]+=e.clientX-drag[0];pan[1]+=e.clientY-drag[1];drag=[e.clientX,e.clientY];draw();
};
canvas.onlostpointercapture=()=>drag=null;
$('full').onclick=async()=>{
  release();try{
    if(document.fullscreenElement)await document.exitFullscreen();else await document.documentElement.requestFullscreen();
  }catch{toast('浏览器不支持全屏')}
};
document.onfullscreenchange=()=>{document.body.classList.toggle('wide',!!document.fullscreenElement);text('full',document.fullscreenElement?'退出全屏':'⛶ 全屏')};
new ResizeObserver(draw).observe(canvas);
$('export').onclick=()=>{
  const a=document.createElement('a');a.href=canvas.toDataURL('image/png');a.download='MentorPi-'+Date.now()+'.png';a.click();
};
let audio,lastBeep=0;
$('sound').onchange=()=>{
  if($('sound').checked){audio=audio||new AudioContext();audio.resume()}
};
function alerts(d){
  const dist=[Infinity,Infinity,Infinity,Infinity];
  for(const [x,y] of d.scan||[]){
    let i=(Math.round(Math.atan2(y,x)*2/Math.PI)+4)%4;
    dist[i]=Math.min(dist[i],Math.hypot(x,y));
  }
  const labels=['前','左','后','右'];
  let enabled=$('alert').checked,nearest=Math.min(...dist),show=enabled&&nearest<.6&&!preview;
  text('ranges',enabled?dist.map((r,i)=>labels[i]+(isFinite(r)?r.toFixed(2):'—')).join('  ')+' m':'障碍提示已关闭');
  const warn=$('warning');warn.hidden=!show;
  if(!show)return;
  warn.style.background=nearest<.3?'#8b2635':'#583914';warn.style.color=nearest<.3?'#fff':'#ffda89';
  warn.textContent=(d.kind==='demo'?'样例 · ':'')+labels[dist.indexOf(nearest)]+'方 '+nearest.toFixed(2)+' m · 仅提示';
  if(d.kind==='live'&&$('sound').checked&&audio&&performance.now()-lastBeep>1000){
    let a=audio.createOscillator(),gain=audio.createGain();gain.gain.value=.05;a.frequency.value=nearest<.3?900:540;
    a.connect(gain).connect(audio.destination);a.start();a.stop(audio.currentTime+.08);lastBeep=performance.now();
  }
}
$('alert').onchange=()=>alerts(latest);
let first=true,alarm=false;
async function refresh(){
  try{
    latest=await request('/api/map');
    const offline=latest.kind==='history';
    $('newmap').disabled=latest.kind==='demo'||offline||preview;
    $('save').disabled=offline||preview||!latest.grid;
    if(offline&&first)tab='all';
    text('hz',latest.hz?'雷达 '+latest.hz.toFixed(1)+' Hz':'雷达 —');
    if(!preview){shown=latest;if(first&&['demo','history'].includes(latest.kind))setView('global');else draw()}
    alerts(latest);first=false;
    $('recover').hidden=!latest.problem||preview;
    if(latest.problem&&!alarm){
      alarm=true;toast('定位异常 · 请停车后选择新地图、历史重定位或结束建图');
    }
    if(!latest.problem)alarm=false;
  }catch{latest={note:'地图服务不可用 · 遥控独立运行'};alerts(latest);if(!preview){shown=latest;draw()}}
  if(latest.kind!=='history')setTimeout(refresh,latest.kind==='demo'?3000:300);
}

async function action(fn){
  try{await fn()}catch(e){toast(e.message||'操作未完成')}
}
function button(parent,label,fn){
  const b=document.createElement('button');b.textContent=label;b.onclick=()=>action(fn);parent.append(b);return b;
}
function title(v){return (v.kind==='manual'?'★ ':'')+v.stamp+' #'+v.id+' '+v.name}
async function save(){
  release();
  if(preview||!latest.grid)return toast('请先返回当前地图');
  const name=prompt('存档名称（可留空，自动记录时间）','');
  if(name===null)return;
  const memo=prompt('备注（可留空）','');
  if(memo===null)return;
  toast('正在保存…');
  const result=await request('/api/save',{name,memo},90000);
  toast('已保存 #'+result.id+' '+(result.warning||''));
}
$('save').onclick=()=>action(save);
function version(v){return request('/api/version?id='+v.id)}
async function readList(){
  const d=await request('/api/versions');
  snapshots=d.items.reverse();
  text('used',(d.size/1048576).toFixed(2)+' MB · '+snapshots.length+' 个版本'+(d.available<1073741824?' · 磁盘剩余不足 1 GB':''));
}
function previewFrame(a,v,b=null){
  release();preview=true;renderState();$('lib').close();shown=a;overlay=b;
  alerts(latest);$('timeline').hidden=false;
  index=snapshots.findIndex(item=>item.id===v.id);
  $('scrub').max=snapshots.length-1;$('scrub').value=index;
  text('when',title(v));setView('global');
}
async function previewVersion(i){
  const token=++historyRequest,v=snapshots[i],d=await version(v);
  if(token===historyRequest)previewFrame(d,v)
}
$('scrub').oninput=e=>action(()=>previewVersion(+e.target.value));
$('back').onclick=()=>{
  ++historyRequest;preview=false;overlay=null;shown=latest;$('timeline').hidden=true;renderState();setView('follow');
};
$('history').onclick=()=>action(async()=>{
  release();await readList();if(!snapshots.length)return toast('暂无历史，请先保存地图');
  await previewVersion(snapshots.length-1);
});
async function restart(v){
  release();
  if(!stationState?.live)return toast('离线预览不能启动建图');
  const payload={};
  if(v){
    const f=await version(v),p=f.path.at(-1);
    if(!v.full||!p)throw Error('请选有完整位姿图和车姿的版本');
    const val=prompt('确认车辆已停稳。请输入车在旧地图中的 X、Y（米）、朝向（度），用逗号分隔。请按实际位置调整。',[p[1],p[2],p[3]*180/Math.PI].map(n=>n.toFixed(3)).join(','));
    if(!val)return;
    const xyz=val.split(/[,，]/);
    if(xyz.length!==3||xyz.some(n=>!n.trim()||!Number.isFinite(Number(n))))throw Error('坐标格式无效');
    payload.id=v.id;payload.pose=xyz.map(Number);payload.pose[2]*=Math.PI/180;
  }
  if(!confirm(v?'保留所有旧版本，按此位置重新定位并新建分支？':'将当前地图存档并从空白开始？请确认车辆已停稳。'))return;
  $('lib').close();$('back').click();toast('正在切换场次…');
  await request('/api/restart',payload,130000);toast('已切换，等待定位验证');
}
$('newmap').onclick=()=>action(()=>restart());
let observer=new IntersectionObserver(entries=>{
  for(const e of entries)if(e.isIntersecting){observer.unobserve(e.target);e.target.load()}
},{root:$('lib')});
function row(parent,v){
  const el=document.createElement('div');el.className='entry';parent.append(el);
  const thumb=document.createElement('canvas');thumb.width=176;thumb.height=120;el.append(thumb);
  thumb.load=async()=>{
    try{
      const d=await version(v),[z,x,y]=fit(174,118,d),c=thumb.getContext('2d');
      c.translate(88,60);c.scale(z,-z);c.translate(-x,-y);paintLayer(c,d);
    }catch{}
  };
  observer.observe(thumb);
  const info=document.createElement('div');el.append(info);
  const heading=document.createElement('strong');heading.textContent=title(v);
  if(v.kind==='manual')heading.style.color='#ffd177';
  const memo=document.createElement('small');
  memo.textContent=(v.full?'完整':'预览')+' · '+v.session.slice(0,6)+(v.parent?' · 来自 #'+v.parent:'')+' '+v.memo;
  info.append(heading,document.createElement('br'),memo);
  button(el,'预览',()=>previewVersion(snapshots.indexOf(v)));
  button(el,'对比',async()=>{
    if(!compare){compare=v;text('compareMsg','已选 #'+v.id+'，再选一个同一场次版本对比');return}
    const a=compare;compare=null;text('compareMsg','');
    if(a.session!==v.session)throw Error('请在同一场次内选择两个版本，避免坐标错位');
    const [first,second]=[a,v].sort((l,r)=>l.id-r.id);
    const frames=await Promise.all([version(first),version(second)]);
    previewFrame(frames[0],first,frames[1]);text('when','#'+first.id+' → #'+second.id);
  });
  if(v.full&&stationState?.live)button(el,'恢复续建',()=>restart(v));
  button(el,'导出',async()=>{
    const a=document.createElement('a');a.download='map-'+v.id+'.json';
    a.href=URL.createObjectURL(new Blob([JSON.stringify({version:v,frame:await version(v)})],{type:'application/json'}));
    a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000);
  });
  if(latest.kind==='history')return;
  button(el,'改名',async()=>{
    const name=prompt('重命名',v.name);if(!name)return;
    await request('/api/edit',{id:v.id,name});await readList();entries();
  });
  button(el,'移除',async()=>{
    if(!confirm('从列表移除 #'+v.id+'？保留底层数据及分支依赖。'))return;
    await request('/api/edit',{id:v.id,name:null});await readList();entries();
  });
}
function entries(){
  observer.disconnect();
  const list=$('entries');list.replaceChildren();let groups=new Map();
  const q=$('search').value.trim().toLowerCase();
  for(const b of $('tabs').children)b.classList.toggle('active',b.dataset.tab===tab);
  for(const v of [...snapshots].reverse()){
    if(tab!=='all'&&v.kind!==tab||!(title(v)+' '+v.memo).toLowerCase().includes(q))continue;
    if(tab!=='automatic'){row(list,v);continue}
    const id=v.stamp.slice(0,10)+' · 场次 '+v.session.slice(0,6);
    if(!groups.has(id))groups.set(id,[]);
    groups.get(id).push(v);
  }
  for(const [id,items] of groups){
    const det=document.createElement('details'),summary=document.createElement('summary');
    summary.textContent=id+' · '+items.length+' 个版本';det.append(summary);list.append(det);
    for(const v of items)row(det,v);
  }
  if(!list.childElementCount)list.textContent='暂无匹配的存档';
}
for(const b of $('tabs').children)b.onclick=()=>{tab=b.dataset.tab;entries()};
$('search').oninput=entries;
$('library').onclick=()=>action(async()=>{
  release();compare=null;text('compareMsg','');$('search').value='';await readList();$('lib').showModal();entries()
});
$('close').onclick=()=>$('lib').close();
$('relocate').onclick=()=>{tab='all';$('library').click()};
$('startNew').onclick=()=>action(()=>restart());
$('endMap').onclick=()=>action(async()=>{
  release();
  if(confirm('保存最后可用地图并停止本次建图？'))await request('/api/restart',{finish:true},90000)
});
refresh();
}
