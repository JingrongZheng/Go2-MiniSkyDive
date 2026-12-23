const $ = s => document.querySelector(s);
let x=6.5,y=8.3,a=0,pose='站立',locked=false,taken=false,job=null;
const {sin,cos,PI,floor,min,abs}=Math;
const scene=$('#scene').getContext('2d');
let movingTarget=null;
function ray(angle){
  const dx=sin(angle),dy=-cos(angle);
  const hit=targetRange(movingTarget,x,y,dx,dy);
  for(let d=.01;d<20;d+=.01){
    if(d>=hit)return {d:hit,t:'5',u:x+hit*dx,v:y+hit*dy,side:false};
    const u=x+d*dx,v=y+d*dy,t=map[floor(v)]?.[floor(u)];
    if(t!==' ') return {d,t,side:abs(u-Math.round(u))<.01,u,v};
  }
}
const gears = [...document.querySelectorAll('#gears button')];
let gear = 0;
gears.forEach((el,i)=>{
  const {name,linear,angular}=DriveExecutor.gears[i];
  el.innerHTML=name+' <code>'+linear.toFixed(2)+' m/s · '+angular.toFixed(2)+' rad/s</code>';
  el.onclick=()=>command(name);
});
let truth=false,cells=new Uint8Array(3600).fill(255),gridX=0,gridY=0;
$('#sensor').onclick=()=>{
  resetRegion();
  truth=!truth;
  $('#sensor').textContent=truth?'真值调试':'传感器';
  odometry();
};
const raster=document.createElement('canvas');
raster.width=raster.height=60;
const brush=raster.getContext('2d');
function paintGrid(){
  for(let n=0;n<3600;n++){
    const v=cells[n];
    brush.fillStyle=v===255?'#101820':v===254?'#fa7364':v>160?'#cb8742':v?'#825b36':'#223b42';
    brush.fillRect(n%60,Math.floor(n/60),1,1);
  }
  ctx.imageSmoothingEnabled=false;
  ctx.drawImage(raster,gridX/10,gridY/10,6,6);
}
const trail=[[x,y]], plot=$('#path'), ctx=plot.getContext('2d');
let travel=0;
function odometry(){
  const [px,py]=trail.at(-1);
  if(px!==x || py!==y){
    travel+=Math.hypot(x-px,y-py);
    trail.push([x,y]);
  }
  const [ox,oy]=trail[0];
  $('#total').textContent='累计 '+travel.toFixed(2)+' m';
  $('#coords').innerHTML='<span>X '+(oy-y).toFixed(2)+' m</span><span>Y '+(ox-x).toFixed(2)+' m</span><span>'+$('#heading').textContent+'</span>';
  const w=plot.clientWidth,h=plot.clientHeight;
  if(!w||!h)return;
  plot.width=w*2;plot.height=h*2;
  unit=min(w,h)/6;
  ctx.scale(2,2);
  ctx.translate(w/2,h/2);
  ctx.scale(unit,unit);
  // Rotate world points into the robot frame. Up is always forward.
  ctx.save();
  ctx.rotate(-a);
  ctx.translate(-x,-y);
  if(!truth)paintGrid();
  else {
  ctx.fillStyle='#223b42';
  ctx.fillRect(0,0,map[0].length,map.length);
  const obstacles=new Path2D();
  map.forEach((row,j)=>[...row].forEach((cell,i)=>{
    if(cell!==' ')obstacles.rect(i,j,1,1);
  }));
  ctx.lineWidth=.56;
  ctx.strokeStyle='#b37c39';
  ctx.stroke(obstacles);
  ctx.fillStyle='#465565';
  ctx.fill(obstacles);
  }
  ctx.restore();

  // Clip the camera cone to the first hit and account for object-fit: cover.
  const view=$('.view');
  const half=Math.atan(min(480,270*view.clientWidth/view.clientHeight)/530);
  ctx.beginPath();ctx.moveTo(0,0);
  for(let i=0;i<=100;i++){
    const angle=half*(i/50-1),r=ray(a+angle).d;
    ctx.lineTo(r*sin(angle),-r*cos(angle));
  }
  ctx.closePath();
  ctx.fillStyle='#bafa6d32';ctx.fill();
  ctx.strokeStyle='#bafa6d99';ctx.lineWidth=1/unit;ctx.stroke();
  ctx.strokeStyle='#cee9ff22';
  ctx.beginPath();
  const extent=Math.ceil(Math.max(w,h)/unit);
  for(let k=-extent;k<=extent;k++){
    ctx.moveTo(k/2,-extent);ctx.lineTo(k/2,extent);
    ctx.moveTo(-extent,k/2);ctx.lineTo(extent,k/2);
  }
  ctx.stroke();
  ctx.save();
  ctx.rotate(-a);
  ctx.translate(-x,-y);
  ctx.beginPath();
  worldToPlot=ctx.getTransform();
  if(preview){
    ctx.fillStyle='#53e8ff88';
    for(const n of preview.region)ctx.fillRect((gridX+n%60)/10,(gridY+floor(n/60))/10,.1,.1);
  }
  for(const point of trail)ctx.lineTo(...point);
  ctx.strokeStyle='#65d6ff';ctx.lineWidth=3/unit;ctx.stroke();
  ctx.fillStyle='#65d6ff';
  ctx.beginPath();ctx.arc(ox,oy,4/unit,0,2*PI);ctx.fill();
  const target=preview?.goal||activeGoal;
  if(target)marker(ctx,target.x,target.y,7/unit);
  ctx.restore();
  ctx.fillStyle='#101820aa';ctx.fillRect(-.28,-.28,.56,.56);
  ctx.fillStyle='#bef76c';
  ctx.fill(new Path2D('M0 -.26L.21 .2L0 .12L-.21 .2Z'));
}
let unit,worldToPlot,activeGoal=null;
plot.onclick=e=>{
  if(!ready())return;
  if(!worldToPlot||drag)return;
  const rect=plot.getBoundingClientRect();
  const pixel=new DOMPoint((e.clientX-rect.left)*plot.width/rect.width,
    (e.clientY-rect.top)*plot.height/rect.height);
  const {x:u,y:v}=pixel.matrixTransform(worldToPlot.inverse());
  navigateXY(u,v);
};
function navigateXY(u,v){
  if(!ready())return;
  const reason=truth?'真值调试仅查看':performance.now()-lastFrame>400?'地图过期':
    goalRejection({data:cells,left:gridX,top:gridY},u,v);
  if(reason){
    $('#navStatus').textContent=reason;
    return;
  }
  resetRegion();
  const nav=job==='导航';
  command(nav?'改目标:'+u+':'+v+':'+activeGoal.id:'导航:'+u+':'+v);
}
function toggleMap(){
  $('#zoom').textContent=$('.scan').classList.toggle('large')?'收起':'放大';
}
$('#zoom').onclick=toggleMap;
document.addEventListener('keydown',e=>{
  if(e.key==='Escape' && $('.scan.large'))toggleMap();
});
const resize=new ResizeObserver(odometry);
resize.observe(plot);
resize.observe($('.view'));

const layer=$('#selection'), ink=layer.getContext('2d'),measure=$('#measure');
const hint='单击测距 · 框选松开即导航';
class RGBDProvider {
  sequence=0;
  constructor(){
    this.raw=document.createElement('canvas').getContext('2d',{willReadFrequently:true});
    this.raw.canvas.width=RGBD.K.w;
    this.raw.canvas.height=RGBD.K.h;
  }
  publish(canvas,depth,pose){
    this.raw.drawImage(canvas,0,0);
    this.frame={...pose,depth};
  }
  read(){
    const {w,h}=RGBD.K;
    return {...this.frame,id:++this.sequence,time:performance.now(),
      rgb:this.raw.getImageData(0,0,w,h),intrinsics:{...RGBD.K}};
  }
}
const camera=new RGBDProvider();
let snapshot=null,preview=null,drag=null;
function marker(c,u,v,r){
  c.save();c.beginPath();c.arc(u,v,r,0,2*PI);
  c.strokeStyle='#071e26';c.lineWidth=r*.65;c.stroke();
  c.strokeStyle='#77efff';c.lineWidth=r*.32;c.stroke();
  c.fillStyle='white';c.beginPath();c.arc(u,v,r*.29,0,2*PI);c.fill();c.restore();
}
function resetRegion(reason=hint){
  if(snapshot&&!job){
    $('#navStatus').textContent='单击导航';
    $('#result').textContent='预览已清除';
  }
  snapshot=preview=drag=null;
  ink.clearRect(0,0,960,540);
  measure.textContent=reason;
  odometry();
}
function ready(){
  return online&&!truth&&!locked&&(!job||(job==='导航'&&activeGoal))&&!held&&pose==='站立'&&performance.now()-lastFrame<=400;
}
function capture(){
  resetRegion();
  if(!ready()){measure.textContent='请在传感器模式下站稳并等待地图更新';return null}
  snapshot=camera.read();
  snapshot.navId=activeGoal?.id;
  return {...snapshot,depth:snapshot.depth.slice()};
}
function boxInk([l,t,r,b]){
  ink.clearRect(0,0,960,540);
  if(drag&&snapshot)ink.putImageData(snapshot.rgb,0,0);
  ink.save();ink.fillStyle='#55defb26';ink.strokeStyle='#72edff';ink.lineWidth=2;
  ink.fillRect(l,t,r-l,b-t);ink.strokeRect(l,t,r-l,b-t);ink.restore();
}
function selectRegion(id,box){
  if(!ready()||!snapshot||snapshot.id!==id)return {reason:'帧失效或地图不可用'};
  const result=RGBD.preview(snapshot,id,box,{x,y,a,pose,navId:activeGoal?.id},{data:cells,left:gridX,top:gridY},performance.now());
  if(!result.region.length&&result.reason==='选区无效'){resetRegion(result.reason);return result}
  if(job==='导航'){
    ink.clearRect(0,0,960,540);
    measure.textContent=result.goal?'导航中 · 拖框可更新目标':result.reason+' · 继续原导航';
    snapshot=null;
    return result;
  }
  preview=result;
  $('#navStatus').textContent=result.goal?'测距预览 · 拖框导航':result.reason;
  $('#result').textContent=result.goal?'已选目标 · 尚未出发':result.reason;
  boxInk(box.map((n,i)=>n*(i%2?539:959)));
  const g=result.goal;
  if(g)marker(ink,g.u,g.v,9);
  measure.textContent=g?'预览 · 前 '+g.forward.toFixed(2)+' m · '+(g.left>=0?'左 ':'右 ')+abs(g.left).toFixed(2)+' m · Esc 清除':result.reason;
  odometry();
  return structuredClone(result);
}
// Ordered normalized corners [left, top, right, bottom]. Never issue motion here.
window.simRGBD={capture,selectRegion};
function pointerPixel(e){
  const r=layer.getBoundingClientRect();
  return RGBD.pixel(e.clientX-r.left,e.clientY-r.top,r.width,r.height);
}
function bounds(e){
  const [u,v]=pointerPixel(e),[l,t]=drag.start;
  return [min(l,u),min(t,v),Math.max(l,u),Math.max(t,v)];
}
layer.onpointerdown=e=>{
  if(!e.isPrimary||e.button!==0||drag||!capture())return;
  drag={start:pointerPixel(e),pointer:e.pointerId,x:e.clientX,y:e.clientY};
  layer.setPointerCapture(e.pointerId);
  ink.putImageData(snapshot.rgb,0,0);
  measure.textContent=job==='导航'?'冻结选区 · 松开更新目标 · Space 停止':'松开框选即导航 · Esc 取消';
};
layer.onpointermove=e=>{if(drag?.pointer===e.pointerId)boxInk(bounds(e))};
layer.onpointerup=e=>{
  if(drag?.pointer!==e.pointerId)return;
  const r=layer.getBoundingClientRect();
  if(e.clientX<r.left||e.clientX>=r.right||e.clientY<r.top||e.clientY>=r.bottom){
    resetRegion('已取消框选');return;
  }
  const boxSelected=abs(e.clientX-drag.x)>=5&&abs(e.clientY-drag.y)>=5;
  const box=bounds(e).map((n,i)=>n/(i%2?539:959));
  drag=null;
  if(!ready()){resetRegion('地图不可用');return}
  const {goal}=selectRegion(snapshot.id,box);
  if(boxSelected&&goal)navigateXY(goal.x,goal.y);
};
layer.onpointercancel=()=>resetRegion();
window.addEventListener('blur',()=>{if(drag)resetRegion()});
document.addEventListener('keydown',e=>{if(e.key==='Escape')resetRegion()});
setInterval(()=>{
  if(snapshot&&(!ready()||performance.now()-snapshot.time>(snapshot.navId!=null?1500:15000)))resetRegion('预览已过期 · 请重新选择');
},100);


function guides(c,height){
  c.save();
  c.strokeStyle='#a3ffde';c.fillStyle='#ddfff3';c.lineWidth=2;c.font='bold 15px monospace';
  c.shadowColor='#102725';c.shadowBlur=4;
  const near=height*530/268;
  for(const side of [-1,1]){
    c.beginPath();
    for(let d=near;d<=3;d+=.025){
      if(ray(a+Math.atan(side*.28/d)).d<Math.hypot(d,.28))break;
      c.lineTo(480+side*.28*530/d,270+height*530/d);
    }
    c.stroke();
  }
  for(const d of [.5,1,2]){
    if(d<near || ray(a).d<d)continue;
    const v=270+height*530/d,u=.28*530/d;
    c.setLineDash([6,6]);c.beginPath();c.moveTo(480-u,v);c.lineTo(480+u,v);c.stroke();
    c.fillText(d+' m',488,v-6);
  }
  c.restore();
}
function draw(){
  const c=scene, height=pose==='站立'?.48:pose==='坐下'?.32:.17;
  const depth=RGBD.planes(height);
  const gradient=c.createLinearGradient(0,0,0,540);
  ['#27333d','#96acb5','#cbd7df','#858b8f','#45494e'].forEach((color,i)=>gradient.addColorStop(i/4,color));
  c.fillStyle=gradient;c.fillRect(0,0,960,540);
  // Project the floor joints, safety stripes and overhead lighting in world coordinates.
  for(let row=1;row<=270;row++){
    for(const ceiling of [false,true]){
      const depth=(ceiling?3-height:height)*530/row;
      if(depth>16)continue;
      for(let col=0;col<960;col+=2){
        const offset=(col-480)*depth/530;
        const u=x+depth*sin(a)+offset*cos(a),v=y-depth*cos(a)+offset*sin(a);
        const line=abs(u-Math.round(u))<.008||abs(v-Math.round(v))<.008;
        const color=ceiling?(abs(u%2-.5)<.07&&v%2<1.45?'#f4ffff':line?'#283542':null):
          abs(abs(u-6.5)-1.2)<.045?'#eaae43':line?'#424950':null;
        if(color){c.fillStyle=color;c.fillRect(col,270+(ceiling?-row:row),2,1)}
      }
    }
  }
  for(let i=0;i<960;i++){
    const theta=Math.atan((i-480)/530);
    const {d,t,u,v,side}=ray(a+theta);
    const scale=530/(d*cos(theta)),base=270+height*scale;
    const h=scale*[0,3,1.85,1.85,.83,1.22][t],s=(side?v:u)%1;
    RGBD.surface(depth,i,base-h,base,d*cos(theta));
    if(t==='5'){
      const light=Math.max(0,1-Math.hypot(u-movingTarget.x-.11,v-movingTarget.y+.1)*2.6);
      c.fillStyle='hsl(322 82% '+(31+light*35)+'%)';c.fillRect(i,base-h,1,h);
      c.fillStyle='#ffe3f4';c.fillRect(i,base-h*.8,1,h*.07);c.fillRect(i,base-h*.22,1,h*.07);
      continue;
    }
    c.fillStyle=['','#9caab7','#32648b','#c25c31','#c6945d'][t];
    c.fillRect(i,base-h,1,h);
    c.fillStyle='rgba(8,16,24,'+min(.75,d*.045+(side?.2:0))+')';
    c.fillRect(i,base-h,1,h);
    c.fillStyle='#09121b55';
    if(s<.025||s>.975||t!=='4'&&s*9%1<.23)c.fillRect(i,base-h,1,h);
    for(const f of [0,.06,.94])c.fillRect(i,base-h+f*h,1,.034*h);
    if(t==='4')c.fillRect(i,base-h+s*h*.94,1,h*.06);
    if(t==='1') {c.fillStyle='#23415b';c.fillRect(i,base-scale,1,scale)}
    if(s>.12&&s<.34&&t!=='1'){c.fillStyle='#dedbd0';c.fillRect(i,base-h*.78,1,scale*.1)}
  }
  $('#heading').textContent='航向 '+((Math.round(a*180/PI)%360+360)%360)+'°';
  camera.publish(c.canvas,depth,{x,y,a,pose,height});
  guides(c,height);

  odometry();
  $('#pose').textContent=pose;
  $('#distance').textContent='前方 '+ray(a).d.toFixed(2)+' m';
  $('#ranges').innerHTML=['前','右','后','左'].map((s,i)=>{
    const t=i*PI/2;
    return '<span style="left:'+(50+36*sin(t))+'%;top:'+(50-42*cos(t))+'%">'+s+' '+ray(a+t).d.toFixed(2)+'m</span>';
  }).join('');
}
const network=location.search==='?bridge';
const local=network?null:new Simulator();
let socket,lastFrame=0,lastState=0,online=!network;
let held=null,pendingKey=null;
function drive(name){
  if(job==='导航'){
    pendingKey=name;
    command('取消导航');
  }else command(name);
}
function clearHold(){
  if(!held)return;
  clearInterval(held.timer);
  held=null;
}
function release(){
  if(!held)return;
  const active=held.active;
  clearHold();
  if(active){pendingKey=null;command('松开')}
}
function command(name){
  if(drag)resetRegion();
  if(['停止','锁定','接管'].includes(name)){pendingKey=null;clearHold()}
  if(network){
    if(online && socket.readyState===1)socket.send(name);
  }else{
    local.command(name,performance.now());
    render(local.state);
  }
}
function render(s){
  const changed=x!==s.x||y!==s.y||a!==s.a||pose!==s.pose;
  ({x,y,a,pose,locked,taken,gear}=s);
  const wasNavigating=job==='导航';
  job=s.action;
  activeGoal=s.navigation||null;
  const targetChanged=movingTarget?.x!==s.target?.x||movingTarget?.y!==s.target?.y;
  movingTarget=s.target?{...s.target}:null;
  $('#wander').textContent=movingTarget?'移动物体 · 开':'移动物体 · 关';
  $('#wander').setAttribute('aria-pressed',String(!!movingTarget));
  if(job==='导航'&&!drag)measure.textContent='导航中 · 拖框更新目标 · Space 停止';
  if(wasNavigating&&!job)measure.textContent=hint;
  if(wasNavigating||job==='导航'||locked||job||s.message.startsWith('拒绝导航')||s.message.startsWith('导航受阻'))
    $('#navStatus').textContent=locked?'已锁定':job==='导航'?'导航中':job?'运动中':s.message;
  else if($('#navStatus').textContent==='已锁定'||$('#navStatus').textContent==='运动中')
    $('#navStatus').textContent='单击导航';
  if(pendingKey && !job){
    const next=pendingKey;
    pendingKey=null;
    if(!locked && online && ['导航已取消','已到达'].includes(s.message)){
      command(next);
      if(local)return;
    }
  }
  if(locked||!online||(!job&&!pendingKey&&held?.active&&performance.now()-held.start>200))clearHold();
  const warning=online&&locked&&job?(taken?'已接管':'已锁定')+' · 表演仍在执行':!online?'连接中断 · 请刷新':taken?'遥控器已接管':locked?'运动已锁定':'';
  $('.overlay').hidden=!warning;
  $('.overlay').textContent=warning;
  $('#mode').textContent=warning||'● AI 驾驶';
  $('#state').textContent=warning?'暂停':job?'执行中':'静止';
  $('#result').textContent=preview&&!job&&!locked?(preview.reason||'已选目标 · 尚未出发'):s.message;
  $('#take').textContent=taken?'结束接管':'模拟遥控器接管';
  $('#lock').textContent=locked?'解除锁定':'▣　停止并锁定';
  $('#lock').disabled=taken||!online||!!(job&&locked);
  $('#take').disabled=!online;
  gears.forEach((el,i)=>el.setAttribute('aria-pressed',i===gear));
  if(job||locked)$('#catalog').hidePopover();
  document.querySelectorAll('#skills button,#gears button,#gestures button').forEach(btn=>{
    btn.disabled=!!(locked||job||(btn.closest('#gestures')&&pose!=='站立'));
    btn.classList.toggle('current',!!job&&btn.dataset.name===job);
    btn.classList.toggle('selected',btn.textContent===pose);
  });
  if(snapshot&&(locked||snapshot.navId!==activeGoal?.id||(!activeGoal&&(changed||job)))){
    resetRegion("位姿或状态已改变");
    $('#result').textContent=s.message;
  }
  if(changed||targetChanged)draw();
}
for(const [name,phases] of gestures){
  const btn=document.createElement('button');
  btn.innerHTML=name+'<code>'+(phases.length*.8).toFixed(1)+' s</code>';
  btn.onclick=()=>command(name);
  $('#gestures').append(btn);
}
for(const label of poses){
  const btn=document.createElement('button');
  btn.textContent=btn.dataset.name=label;
  btn.onclick=()=>command(label);
  $('#skills').append(btn);
}
$('#stop').onclick=()=>command('停止');
$('#take').onclick=()=>command(taken?'释放':'接管');
$('#lock').onclick=()=>command(locked?'解锁':'锁定');
$('#expand').onclick=()=>document.fullscreenElement?document.exitFullscreen():$('.feed').requestFullscreen();
function begin(key,id){
  const input={id,start:performance.now(),active:false};
  held=input;
  input.timer=setTimeout(()=>{
    input.active=true;
    input.timer=setInterval(()=>command('续按'),100);
    drive('按住:'+key);
  },160);
}
window.addEventListener('blur',release);
document.onkeyup=e=>{
  if(held?.id!==e.code)return;
  const tap=!held.active;
  release();
  if(tap)drive('点按:'+e.code.slice(-1));
};
document.onkeydown=e=>{
  if(e.repeat||e.ctrlKey||e.altKey||e.metaKey)return;
  const key=e.code.slice(-1);
  if(e.code==='Key'+key && directions[key] && !locked && pose==='站立'){
    if(job&&job!=='导航'&&!held)return;
    if(job==='导航' && !e.shiftKey)command('取消导航');
    release();
    if(e.shiftKey)drive('定时:'+key);
    else begin(key,e.code);
  }
  if(e.code==='Space'){e.preventDefault();command('停止')}
};
document.onvisibilitychange=()=>{if(document.hidden)command('停止')};
setInterval(()=>$('time').textContent=new Date().toTimeString().slice(0,8),500);
function receive(grid,s){
  cells=grid;
  gridX=origin(s.x);gridY=origin(s.y);
  lastFrame=performance.now();
  odometry();
}
$('#wander').onclick=()=>{
  if(!online)return;
  if(local){local.toggleTarget(performance.now());render(local.state)}
  else command('切换移动物体');
};
draw();
if(local){
  render(local.state);
  const update=()=>{
    receive(local.frame(performance.now()),local.state);
    if(local.state.target)render(local.state);
  };
  update();
  setInterval(update,100);
  setInterval(()=>{
    if(local.task){
      local.step(performance.now());
      render(local.state);
    }
  },50);
}else{
  $('#link').textContent='网络模拟';
  render({x,y,a,pose,locked:true,gear:0,message:'等待模拟服务'});
  socket=new WebSocket('ws://'+location.host+'/sim');
  socket.binaryType='arraybuffer';
  let pending,fail=false;
  function disconnect(){
    fail=true;online=false;
    clearInterval(timer);
    socket.close();
    render({x,y,a,pose,locked:true,gear,message:'已断开，动作状态未知'});
  }
  const timer=setInterval(()=>{
    if(socket.readyState!==1)return;
    const now=performance.now();
    if(now-lastFrame>800||now-lastState>800)return disconnect();
    socket.send('ping');
  },100);
  socket.onopen=()=>{lastFrame=lastState=performance.now()};
  socket.onclose=disconnect;
  socket.onmessage=({data})=>{
    if(fail||data==='pong')return;
    if(typeof data==='string'){
      pending=JSON.parse(data);
      lastState=performance.now();
      if(online)render(pending);
    }else{
      if(!pending||data.byteLength!==3600)return disconnect();
      if(!online){online=true;render(pending)}
      receive(new Uint8Array(data),pending);
    }
  };
}
