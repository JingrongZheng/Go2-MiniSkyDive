const $ = s => document.querySelector(s);
const map = [
  '111111111111',
  '1          1',
  '1  22   33 1',
  '1  22   33 1',
  '1          1',
  '12   4   221',
  '12       221',
  '1  33    221',
  '1  33   4  1',
  '1          1',
  '1  22  33  1',
  '111111111111'
];
let x=6.5,y=8.3,a=0,pose='站立',locked=false,taken=false,job=null;
const {sin,cos,PI,floor,min,abs}=Math;
const scene=$('#scene').getContext('2d');
function ray(angle){
  const dx=sin(angle),dy=-cos(angle);
  for(let d=.01;d<20;d+=.01){
    const u=x+d*dx,v=y+d*dy,t=map[floor(v)]?.[floor(u)];
    if(t!==' ') return {d,t,side:abs(u-Math.round(u))<.01,u,v};
  }
}
const gears = [...document.querySelectorAll('#gears button')];
let gear = 0;
gears.forEach((button,index)=>button.onclick=()=>{
  if(job || locked)return;
  gear=index;
  gears.forEach((el,i)=>el.setAttribute('aria-pressed',i===gear));
});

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
  for(const point of trail)ctx.lineTo(...point);
  ctx.strokeStyle='#65d6ff';ctx.lineWidth=3/unit;ctx.stroke();
  ctx.fillStyle='#65d6ff';
  ctx.beginPath();ctx.arc(ox,oy,4/unit,0,2*PI);ctx.fill();
  if(goal){
    ctx.strokeStyle='#ffdf70';
    ctx.beginPath();ctx.arc(...goal,.13,0,2*PI);ctx.stroke();
  }
  ctx.restore();
  ctx.fillStyle='#101820aa';ctx.fillRect(-.28,-.28,.56,.56);
  ctx.fillStyle='#bef76c';
  ctx.fill(new Path2D('M0 -.26L.21 .2L0 .12L-.21 .2Z'));
}
let unit,goal;
function preview(point){
  goal=point;
  $('#target').hidden=!goal;
  if(goal)$('#target').textContent='仅预览 · 距目标 '+Math.hypot(goal[0]-x,goal[1]-y).toFixed(2)+' m · 清除 ×';
}
plot.onclick=e=>{
  const r=(e.offsetX-plot.clientWidth/2)/unit;
  const f=(plot.clientHeight/2-e.offsetY)/unit;
  preview([x+r*cos(a)+f*sin(a),y+r*sin(a)-f*cos(a)]);
  odometry();
};
$('#target').onclick=()=>{preview(null);odometry()};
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
    const h=scale*[0,3,1.85,1.85,.83][t],s=(side?v:u)%1;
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
  guides(c,height);
  if(goal)preview(goal);
  odometry();
  $('#pose').textContent=pose;
  $('#distance').textContent='前方 '+ray(a).d.toFixed(2)+' m';
  $('#ranges').innerHTML=['前','右','后','左'].map((s,i)=>{
    const t=i*PI/2;
    return '<span style="left:'+(50+36*sin(t))+'%;top:'+(50-42*cos(t))+'%">'+s+' '+ray(a+t).d.toFixed(2)+'m</span>';
  }).join('');
}
function finish(message){
  if(job)cancelAnimationFrame(job.frame);
  job=null;
  $('#catalog').hidePopover();
  $('#gestures').querySelectorAll('button').forEach(btn=>btn.disabled=locked || pose!=='站立');
  gears.forEach(el=>el.disabled=locked);
  $('#result').textContent=message;
  const warning=taken?'遥控器已接管':locked?'运动已锁定':'';
  $('.overlay').hidden=!warning;
  $('.overlay').textContent=warning;
  $('#mode').textContent=warning||'● AI 驾驶';
  $('#state').textContent=warning?'暂停':'静止';
  $('#take').textContent=taken?'结束接管':'模拟遥控器接管';
  $('#lock').textContent=locked?'解除锁定':'▣　停止并锁定';
  $('#lock').disabled=taken;
  document.querySelectorAll('#pad button,#skills button').forEach(btn=>{
    btn.disabled=btn.id!=='stop'&&(locked||(btn.closest('#pad')&&pose!=='站立'));
    btn.classList.remove('current');
    btn.classList.toggle('selected',btn.textContent===pose);
  });
  draw();
}
function run(btn,label,forward,lateral,turn){
  if(job||locked)return;
  const dx=forward*sin(a)+lateral*cos(a),dy=-forward*cos(a)+lateral*sin(a);
  const start=performance.now(),sx=x,sy=y,sa=a;
  const duration=turn ? abs(turn)*PI/180/[.35,.70][gear] :
    Math.hypot(forward,lateral)/[.15,.30][gear] || .8;
  gears.forEach(el=>el.disabled=true);
  $('#library').disabled=true;
  $('#catalog').hidePopover();
  job={};btn.classList.add('current');
  $('#state').textContent='执行中';
  $('#result').textContent=label;
  function step(now){
    const f=min(1,(now-start)/(1000*duration));
    const nx=sx+f*dx,ny=sy+f*dy;
    for(const i of [-.28,.28])for(const j of [-.28,.28]){
      if(map[floor(ny+j)][floor(nx+i)]!==' ')return finish('遇到障碍，已停止');
    }
    x=nx;y=ny;a=sa+f*turn*PI/180;
    if(f===1){
      if(btn.closest('#skills'))pose=label;
      return finish(label+' · 已完成');
    }
    draw();job.frame=requestAnimationFrame(step);
  }
  job.frame=requestAnimationFrame(step);
}
// Each phase lasts 800 ms. Gestures are stationary simulation cues.
const gestures = [
  ['打招呼', ['抬爪','挥爪','收爪']],
  ['点头', ['低头','回正']],
  ['伸懒腰', ['前腿下压','舒展','起身','回正']]
];
for(const [name,phases] of gestures){
  const btn=document.createElement('button');
  btn.textContent=name;
  const duration=document.createElement('code');
  duration.textContent=(phases.length*.8).toFixed(1)+' s';
  btn.append(duration);
  $('#gestures').append(btn);
  btn.onclick=()=>{
    if(job || locked || pose!=='站立')return;
    $('#catalog').hidePopover();
    document.querySelectorAll('#skills button,#gears button,#pad button:not(#stop)').forEach(el=>el.disabled=true);
    $('#state').textContent='执行中';
    const start=performance.now();
    job={};
    function tick(now){
      const index=floor((now-start)/800);
      if(index>=phases.length)return finish(name+' · 已完成');
      $('#result').textContent=name+' · '+phases[index]+'  '+(index+1)+'/'+phases.length;
      job.frame=requestAnimationFrame(tick);
    }
    tick(start);
  };
}
const moves=[
  ['↶','左转 15°',0,0,-15],['↑','前进 20cm',.2],['↷','右转 15°',0,0,15],
  ['←','左移 20cm',0,-.2],['■','停止'],['→','右移 20cm',0,.2],
  ['↰','左转 90°',0,0,-90],['↓','后退 10cm',-.1],['↱','右转 90°',0,0,90]
];
for(const [icon,label,f=0,l=0,t=0] of moves.concat(['站立','坐下','趴下'].map(s=>['',s]))){
  const btn=document.createElement('button');
  btn.innerHTML=(icon?'<em>'+icon+'</em>':'')+label;
  if(abs(t)===90)btn.firstChild.innerHTML='<svg width="24" height="24" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" style="transform:scaleX('+(-t/90)+')"><path d="M19 22V8H4m6-6L4 8l6 6"/></svg>';
  if(label==='停止')btn.id='stop';
  btn.onclick=()=>btn.id?finish('已停止'):run(btn,label,f,l,t);
  $(icon?'#pad':'#skills').append(btn);
}
$('#take').onclick=()=>{
  taken=!taken;locked=true;
  finish(taken?'自动动作已取消':'接管结束，请手动解除锁定');
};
$('#lock').onclick=()=>{
  locked=!locked;finish(locked?'自动动作已取消':'已解锁');
};
$('#expand').onclick=()=>document.fullscreenElement?document.exitFullscreen():$('.feed').requestFullscreen();
document.onkeydown=e=>{
  if(e.code==='Space'){e.preventDefault();finish('已停止')}
};
document.onvisibilitychange=()=>{if(document.hidden&&job)finish('页面隐藏，已停止')};
setInterval(()=>$('time').textContent=new Date().toTimeString().slice(0,8),500);
finish('模拟器已就绪');
