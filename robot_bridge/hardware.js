const $=id=>document.getElementById(id)
ConsoleUI.mount({hardware:true,navigation:false})
$('measure').textContent='D435 · 框选导航不可用'
$('scene').width=640
$('scene').height=480
$('path').width=$('path').height=600
$('link').textContent='真机 · 预检'
$('mode').textContent='接管状态未知'
$('live').textContent='等待前摄'
$('state').textContent='键盘驾驶'
$('heading').textContent='航向未知'
$('lock').textContent='启用键盘'
$('result').textContent='等待控制桥'
$('path').title='启用驾驶与导航后，单击空闲格执行导航'
$('inflation').textContent='膨胀 20 cm'
$('mapNote').textContent='黑色未知'
$('fov').textContent='视场不可用'
$('navStatus').textContent='等待定位'
const cam=$('scene').getContext('2d'), map=$('path').getContext('2d')
const bev=new Go2Providers.BevProvider()
let imageId,rc=null,camAt=-Infinity,mapAt=-Infinity,rcAt=-Infinity
let lens=null
function fieldOfView(k,d){
 if(!k||performance.now()-camAt>800){$('fov').textContent='视场不可用';return}
 const angle=Math.atan(k.cx/k.fx)+Math.atan((k.width-k.cx)/k.fx)
 let cone
 try{cone=Go2Providers.cameraCone(k,d)}
 catch{$('fov').textContent='等待机身姿态';return}
 map.save()
 map.beginPath()
 for(const [forward,left] of cone)map.lineTo(300-left*100,300-forward*100)
 map.fillStyle='rgba(156,242,91,.17)';map.fill()
 map.strokeStyle='rgba(190,247,108,.85)';map.lineWidth=2;map.stroke()
 map.restore()
 $('fov').textContent='水平 '+(angle*180/Math.PI).toFixed(1)+'°'
}
async function poll(path,delay,update){
 try{
  const r=await fetch(path,{signal:AbortSignal.timeout(700)})
  if(r.ok)await update(r)
 }catch{}
 setTimeout(()=>poll(path,delay,update),delay)
}
// Only a drag begun and ended in the same authorized session may submit a goal.
const layer=$('selection'),ink=layer.getContext('2d'),note=$('measure')
layer.width=640;layer.height=480
layer.setAttribute('aria-label','单击或框选测量 · 只读')
const aligned=new Go2Providers.AlignedFrameProvider()
let latestMap=null,pair=null,selection=null
const usesDepth=()=>!!gate&&(!gate.live||gate.nav_enabled===true)&&performance.now()-heard<500
function canNavigate(){
 return usesDepth()&&!gate.paused&&gate.live&&gate.profile==='go2-v4'&&gate.owned&&gate.standing&&
   !gate.resting&&!gate.fault&&!gate.takeover&&(!gate.action||gate.action==='nav')&&fresh()
}
function instruction(){
 if(!usesDepth())return 'D435 · 框选导航不可用'
 if(!gate.owned)return gate.takeover?'遥控接管 · 仅测量':gate.busy?'其他窗口持有控制权 · 仅测量':hint
 if(!canNavigate())return '等待导航就绪'
 return gate.action==='nav'?'导航中 · 拖框更新目标 · Space 停止':'单击测距 · 框选松开即导航'
}
const hint='只读标定 · 拖框测量 · Esc 清除'
let navFeedback='',awaitingGoal=null,trackingGoal=false,authSession=0,wasAuthorized=false
function report(text){
 navFeedback=text
 note.textContent=text||instruction()
}
function rejectDrag(reason){
 clearMeasurement()
 report((gate?.action==='nav'?'未更新，继续原导航 · ':'未执行 · ')+reason)
}
function observeGoal(next){
 if(awaitingGoal){
   if(next.seq!==awaitingGoal.seq||!next.owned||next.fault||next.paused){
     awaitingGoal=null
     trackingGoal=next.action==='nav'
     report(trackingGoal?'':('未执行 · '+(next.fault||next.reason||'控制状态已变化')))
   }else if(performance.now()-awaitingGoal.time>1800){
     awaitingGoal=null
     haltMotion()
     report('未收到目标确认 · 已请求停止，请核实')
   }
 }else if(trackingGoal&&next.action!=='nav'){
   trackingGoal=false
   const reason=next.fault||next.reason||'请检查控制桥'
   report('导航结束 · '+reason)
 }
}
function clearMeasurement(text=instruction()){
 selection=null
 ink.clearRect(0,0,640,480)
 note.textContent=text
}
function marker(ctx,x,y,r){
 ctx.save()
 ctx.beginPath();ctx.arc(x,y,r,0,Math.PI*2)
 ctx.strokeStyle='#031921';ctx.lineWidth=r*.65;ctx.stroke()
 ctx.strokeStyle='#71f6ff';ctx.lineWidth=r*.32;ctx.stroke()
 ctx.beginPath();ctx.arc(x,y,r*.3,0,Math.PI*2);ctx.fillStyle='#fff';ctx.fill()
 ctx.restore()
}
function paintSelection(){
 const {frame,start,end,hit}=selection
 ink.putImageData(frame.rgb,0,0)
 ink.strokeStyle='#ff2633';ink.lineWidth=2
 ink.strokeRect(...start,end[0]-start[0],end[1]-start[1])
 if(hit)marker(ink,hit.u,hit.v,6)
}
function pixel(e){
 const r=layer.getBoundingClientRect()
 return RGBD.pixel(e.clientX-r.left,e.clientY-r.top,r.width,r.height,{w:640,h:480},'contain')
}
layer.onpointerdown=e=>{
 if(!usesDepth()||!e.isPrimary||e.button!==0)return
 const start=pixel(e)
 if(!start)return report('请在相机画面内拖框')
 report('')
 const drive=canNavigate()
 const canStartDrag=drive||(gate.owned&&gate.live&&gate.nav_enabled&&!gate.paused&&!gate.fault&&!gate.takeover&&gate.standing&&fresh()&&(!gate.action||gate.action==='nav'))
 if(gate.owned&&!canStartDrag)return report(gate.fault||(!focused()?'请先聚焦控制台':gate.paused?'等待控制连接恢复':!gate.standing?'等待站姿确认':'等待运动结束和传感器更新'))
 const frozen=!canStartDrag&&selection?.hit&&selection.frame
 if((!frozen&&(!pair||performance.now()-pair.time>1000))||performance.now()-mapAt>800)
   return report('等待 RGB-D 和地图 · 请稍后重新拖框')
 selection={frame:frozen||pair,start,end:start,pointer:e.pointerId,token:canStartDrag?gate.seq:null,session:canStartDrag?authSession:0,
   clientX:e.clientX,clientY:e.clientY}
 layer.setPointerCapture(e.pointerId)
 paintSelection()
 note.textContent=canStartDrag?(gate.action==='nav'?'行进中 · 松开替换目标 · Space 停止':'真机 · 拖框松开即执行 · Space 停止'):gate.takeover?'遥控接管 · 仅测量':gate.busy?'其他窗口控制中 · 仅测量':'未启用驾驶与导航 · 仅测量'
}
layer.onpointermove=e=>{
 if(selection?.pointer!==e.pointerId)return
 const end=pixel(e)
 if(end){selection.end=end;paintSelection()}
}
layer.onpointerup=e=>{
 if(selection?.pointer!==e.pointerId)return
 const end=pixel(e)
 if(!end||!usesDepth())return clearMeasurement()
 const s=selection
 s.pointer=null;s.end=end
 const drag=Math.abs(e.clientX-s.clientX)>=5&&Math.abs(e.clientY-s.clientY)>=5
 const sameAuth=!!s.session&&s.session===authSession
 const h=s.hit=Go2Providers.measureBox(s.frame,s.start,end)
 if(s.token&&drag){
   if(!canNavigate()||!sameAuth)return rejectDrag(gate?.resting?'正在停车，请稍候重框':'控制状态已变 · 请重新拖框')
   const {hit,frame,error}=Go2Providers.resolveDrag(s.frame,pair,s.start,end,performance.now(),gate.action==='nav')
   if(error)return rejectDrag(error)
   if(!Number.isFinite(Number(frame.id)))return rejectDrag('相机时间戳无效')
   awaitingGoal={seq:gate.seq,time:performance.now()}
   send('nav',{forward:hit.forward,left:hit.left,height:hit.height,frame:Number(frame.id)})
   clearMeasurement()
   return report('已发送 · 前 '+hit.forward.toFixed(2)+' m · 等待 NX 确认')
 }
 if(!h)return clearMeasurement('选区中心深度不足 · 请重选')
 if(s.token&&gate.action==='nav')return clearMeasurement()
 if(s.token)setTimeout(()=>{if(selection===s)clearMeasurement()},1500)
 paintSelection()
 note.textContent=(gate?.takeover?'遥控接管 · ':gate?.busy&&!gate.owned?'其他窗口控制 · ':'测量 · ')+'前 '+h.forward.toFixed(2)+' m · '+(h.left>=0?'左 ':'右 ')+
  Math.abs(h.left).toFixed(2)+' m · 离地 '+(100*h.height).toFixed(1)+' cm · Esc 清除'
}
layer.onpointercancel=()=>clearMeasurement()
window.addEventListener('keydown',e=>{
 if(e.code==='Escape'&&usesDepth()&&!gate.owned){
   report('')
   e.preventDefault();e.stopImmediatePropagation();clearMeasurement()
 }
},true)
function drawMeasurement(d){
 const h=gate?.goal?{x:gate.goal[0],y:-gate.goal[1]}:selection?.hit
 if(!h)return
 const dx=h.x-d.x,dy=-h.y-d.y,c=Math.cos(d.yaw),s=Math.sin(d.yaw)
 const u=300+100*(dx*s-dy*c),v=300-100*(dx*c+dy*s)
 if(u<0||u>=600||v<0||v>=600){$('navStatus').textContent='测量点超出 6 m 地图';return}
 map.save();map.strokeStyle='#71f6ff';map.lineWidth=2;map.setLineDash([7,6])
 map.beginPath();map.moveTo(300,300);map.lineTo(u,v);map.stroke();map.restore()
 marker(map,u,v,12)
 const col=Math.floor(d.center[0]+10*dx),row=Math.floor(d.center[1]+10*dy)
 const cell=col>=0&&col<60&&row>=0&&row<60?d.grid[row*60+col]:255
 $('navStatus').textContent=(gate?.goal?'导航目标 · ':'只读落点 · ')+({0:'空闲',128:'膨胀区',254:'障碍',255:'未知'})[cell]+
  ' · 水平距离 '+Math.hypot(dx,dy).toFixed(2)+' m'
 $('navStatus').style.color='#71f6ff'
}
async function cameraPoll(){
 const measuring=usesDepth()&&(!gate.action||gate.action==='nav'),start=performance.now()
 try{
  const r=await fetch(measuring?'/rgbd':'/frame.jpg',{signal:AbortSignal.timeout(1800)})
  if(!r.ok)return
  const id=r.headers.get('X-Frame')
  if(!id||id===imageId)return
  let blob,depth,k
  if(measuring){
   const data=await r.arrayBuffer(),offset=4+new DataView(data).getUint32(0,true)
   const meta=JSON.parse(new TextDecoder().decode(data.slice(4,offset)))
   k=meta.intrinsics
   const split=offset+meta.jpeg_bytes
   if(k.width!==640||k.height!==480||meta.depth!=='float32-le-m'||data.byteLength-split!==640*480*4)return
   depth=new Float32Array(data.slice(split))
   blob=new Blob([data.slice(offset,split)],{type:'image/jpeg'})
  }else blob=await r.blob()
  const bitmap=await createImageBitmap(blob)
  if(bitmap.width!==640||bitmap.height!==480||(measuring&&!usesDepth())){bitmap.close();return}
  cam.drawImage(bitmap,0,0);bitmap.close();imageId=id;camAt=performance.now()
  pair=null
  if(measuring&&latestMap&&camAt-mapAt<700&&camAt-start<1000){
    aligned.publish({id,depthId:id,time:start,pose:'标定',odom:latestMap,depth,
      rgb:cam.getImageData(0,0,640,480),intrinsics:{...k,w:k.width,h:k.height},groundTolerance:.05})
    pair=aligned.read()
  }
  if(!selection&&!navFeedback)note.textContent=measuring?(pair?instruction():'等待 RGB-D 和地图'):gate?.action?'驾驶中 · 松开停止':'D435 · 框选导航不可用'
 }catch{pair=null}
 finally{setTimeout(cameraPoll,measuring?35:85)}
}
poll('/status',250,async r=>{
 const status=await r.json(),k=status.intrinsics
 rc=status.source==='D435'?status.takeover:null;rcAt=performance.now()
 lens=status.source==="D435"&&k&&k.width===640&&k.height===480&&k.fx>0&&k.fy>0&&k.cx>0&&k.cx<640&&k.cy>0&&k.cy<480?k:null
 $('mode').textContent=rc===null?'相机来源未确认':rc?'遥控接管已锁存':'遥控未接管'
})
let mapPress=null
const radar=$('path')
function radarPixel(e){
 const r=radar.getBoundingClientRect()
 return RGBD.pixel(e.clientX-r.left,e.clientY-r.top,r.width,r.height,{w:600,h:600},'contain')
}
radar.onpointerdown=e=>{
 mapPress=null
 if(!e.isPrimary||e.button!==0||!radarPixel(e)||!latestMap)return
 if(!gate?.map_nav||!gate?.owned)return report(gate?.takeover?'遥控接管 · 未执行':gate?.busy?'其他窗口持有控制权':'地图仅预览 · 请先启用驾驶与导航')
 if(!canNavigate()||selection?.pointer!=null||awaitingGoal)return report('等待控制或定位就绪')
 mapPress={id:e.pointerId,x:e.clientX,y:e.clientY,seq:gate.seq,d:latestMap,time:mapAt}
}
radar.onpointercancel=()=>{mapPress=null}
radar.onpointerup=e=>{
 const p=mapPress,uv=radarPixel(e)
 mapPress=null
 if(!p||!uv||p.id!==e.pointerId||Math.hypot(e.clientX-p.x,e.clientY-p.y)>6)return
 if(!canNavigate()||gate.seq!==p.seq||!gate.map_nav||performance.now()-p.time>550)
   return rejectDrag('地图或控制状态已变化 · 请重新点击')
 const {x,y,forward,left,cost}=Go2Providers.mapPoint(p.d,...uv)
 if(cost!==0)return rejectDrag(({128:'膨胀区',254:'障碍物'})[cost]||'未知区域')
 if(Math.hypot(forward,left)<.35||Math.hypot(forward,left)>2.8)
   return rejectDrag('请点击 0.35–2.8 m 内的空闲格')
 awaitingGoal={seq:p.seq,time:performance.now()}
 send('nav',{source:'map',x,y,stamp:p.d.stamp})
 clearMeasurement()
 report('已发送地图目标 · 等待 NX 确认')
}
const checks=['W','S','Q','E','A','D','关']
let inspect='W'
$('inspect').onclick=()=>{inspect=checks[(checks.indexOf(inspect)+1)%checks.length]}
// Mirror trial.check_grid on the displayed frame, independent of motion permissions.
function samplePoints(key){
 if(key==='W'||key==='S')return [.45,.50,.55,.60,.65,.70,.75].map(x=>[key==='W'?x:-x,0])
 if(key==='Q')return [.28,.33,.38,.43,.48].map(y=>[0,y])
 if(key==='E')return [-.28,-.33,-.38,-.43,-.48].map(y=>[0,y])
 const w=key==='A'?1:-1,pts=[]
 for(const deg of [15,25,35,45,55]){
  const ang=w*deg*Math.PI/180,px=.50*Math.cos(ang),py=.50*Math.sin(ang)
  pts.push([px,py],[-px,-py])
 }
 return pts
}
function markBlocks(d,key){
 const c=Math.cos(d.yaw),s=Math.sin(d.yaw)
 const counts={254:0,128:0,255:0},seen=new Set()
 map.strokeStyle='#fff';map.lineWidth=.16
 for(const [rx,ry] of samplePoints(key)){
  const col=Math.floor(d.center[0]+(c*rx-s*ry)*10)
  const row=Math.floor(d.center[1]+(s*rx+c*ry)*10)
  if(col<0||col>=60||row<0||row>=60){counts[255]++;continue}
  const idx=row*60+col
  if(seen.has(idx))continue
  seen.add(idx)
  const v=d.grid[idx]
  if(!v){map.fillStyle='rgba(100,240,255,.28)';map.fillRect(col,row,1,1);continue}
  counts[v]++
  map.strokeRect(col+.1,row+.1,.8,.8)
 }
 $('navStatus').style.color=Object.values(counts).some(Boolean)?'#ffc373':''
 return key+' 白框 · 障碍 '+counts[254]+'　膨胀 '+counts[128]+'　未知 '+counts[255]
}
poll('/data',100,async r=>{
 const d=await r.json()
 if(!bev.update(d,performance.now()))return
 latestMap=d
 mapAt=bev.read().time
 map.clearRect(0,0,600,600);map.save();map.translate(300,300)
 map.rotate(d.yaw-Math.PI/2);map.scale(10,-10);map.translate(-d.center[0],-d.center[1])
 d.grid.forEach((v,i)=>{
  map.fillStyle=({0:'#3e5d72',128:'#dc903a',254:'#ff5151',255:'#090d12'})[v]
  map.fillRect(i%60,Math.floor(i/60),1.03,1.03)
 })
 radar.style.cursor=gate?.map_nav&&canNavigate()?'crosshair':'default'
 $('inspect').textContent='检查 '+inspect+' ▸'
 const blocks=inspect==='关'?'':markBlocks(d,inspect)
 map.restore();fieldOfView(lens,d)
 map.fillStyle='#bef76c';map.fill(new Path2D('M300 276L284 317L300 309L316 317Z'))
 $('coords').textContent='X '+d.x.toFixed(2)+' m　Y '+d.y.toFixed(2)+' m'
 $('heading').textContent='偏航 '+(d.yaw*180/Math.PI).toFixed(1)+'°'
 $('navStatus').textContent=(gate?.map_nav&&canNavigate()&&!gate.action?'单击空闲格导航 · ':'')+(blocks||'雷达在线 · 同步差 '+d.skew+' ms')
 $('navStatus').title='本帧预览，浅蓝为检查区，白框为拦截格。同步差 '+d.skew+' ms'
 if(!blocks)$('navStatus').style.color=''
 drawMeasurement(d)
})
setInterval(()=>{
 const t=performance.now()
 const enabled=usesDepth()
 layer.style.display=enabled?'block':'none'
 layer.setAttribute('aria-label',instruction())
 if(selection&&!!selection.token!==!!gate?.owned)clearMeasurement()
 if(!enabled&&selection)rejectDrag('控制桥未就绪')
 if(selection&&t-mapAt>800)rejectDrag('地图过期')
 $('live').textContent=selection?(selection.token&&selection.pointer!=null?'冻结 · 松开导航':'冻结 · 仅测量'):enabled?'● D435 RGB-D':'● D435'
 if(t-camAt>800){cam.clearRect(0,0,640,480);$('live').textContent='前摄过期'}
 if(t-mapAt>800){map.clearRect(0,0,600,600);$('coords').textContent='';$('heading').textContent='航向未知';$('navStatus').textContent='地图过期'}
 if(t-rcAt>900){rc=null;lens=null;$('mode').textContent='接管状态未知'}
 if(t-camAt>800||t-mapAt>800){$('fov').textContent='视场不可用'}
},100)
let socket,gate,heard=-Infinity
const directions={KeyW:'forward',KeyS:'back',KeyQ:'left',KeyE:'right',KeyA:'ccw',KeyD:'cw',TurnLeft90:'ccw90',TurnRight90:'cw90'}
const caps=[...document.querySelectorAll('.keys kbd')]
const focused=ConsoleUI.focused
function fresh(){
 const t=performance.now()
 return focused()&&!document.hidden&&rc===false&&t-rcAt<900&&t-mapAt<700&&t-camAt<800&&t-heard<500
}
function send(cmd,fields={}){
 if(socket?.readyState===1&&cmd)socket.send(JSON.stringify({...fields,cmd,seq:gate?.seq,profile:'go2-v4'}))
}
function haltMotion(){
 if(selection)clearMeasurement()
 send(gate?.sticky&&gate.owned?'halt':'stop')
}
function stopTrial(){
 if(selection)clearMeasurement()
 if(gate?.owned)send('stop')
}
function canDrive(cmd){
 return fresh()&&!gate?.paused&&ControlManager.allowsStart(Go2Providers.robotState(gate),true)&&gate.clear.includes(cmd)
}
function connect(){
 socket=new WebSocket('ws://127.0.0.1:4177/trial')
 socket.onmessage=e=>{
   try{
     const next=JSON.parse(e.data)
     if(!Array.isArray(next.clear)||typeof next.owned!=='boolean')throw new Error('Invalid bridge state')
     gate=next;heard=performance.now()
     const authNow=next.owned&&next.live&&!next.paused&&!next.fault&&next.takeover===false
     if(authNow!==wasAuthorized){wasAuthorized=authNow;authSession++}
     observeGoal(next)
   }catch{
     stopTrial();gate=null;socket.close()
   }
 }
 socket.onclose=()=>{
   if(awaitingGoal||trackingGoal)report('连接中断 · 请核实停车')
   awaitingGoal=null;trackingGoal=false;gate=null;setTimeout(connect,1500)
 }
}
connect()
cameraPoll()
function pauseTrial(){
 mapPress=null
 if(selection?.pointer!=null)rejectDrag('数据过期或窗口失焦')
 if(gate?.owned)send(gate.sticky?'pause':'stop')
}
window.addEventListener('blur',pauseTrial)
window.addEventListener('pagehide',stopTrial)
ConsoleUI.keys({

 stop:()=>haltMotion(),
 down(e){
 const cmd=directions[e.code]

 if(selection?.pointer!=null)return
 if(gate?.owned&&gate.action==='nav'){haltMotion();return}
 if(inspect!=='关')inspect=e.code==='TurnLeft90'?'A':e.code==='TurnRight90'?'D':e.code.slice(-1)
 if(!canDrive(cmd)){
   const label=e.code==='TurnLeft90'?'↺90°':e.code==='TurnRight90'?'↻90°':e.code.slice(-1)
   denied=gate?.owned&&!gate.action&&!gate.resting&&gate.standing&&!gate.clear.includes(cmd)
     ? label+' 方向有障碍或未知区域':label+' 未执行 · '+(gate?.fault||(!fresh()?'数据未更新':gate?.paused?'控制暂停':'控制状态未就绪'))
   deniedUntil=performance.now()+1800
   return
 }
 if(e.shiftKey&&(e.code.startsWith('Turn')||gate.timed_ms!==2500))return
 denied=''
 if(e.shiftKey){send('timed:'+cmd);return}
 send(cmd)
}
})
document.addEventListener('visibilitychange',()=>{if(document.hidden)pauseTrial()})
for(const id of ['normal','fast'])$(id).onclick=()=>send(id)
const labels={stand:'站立',sit:'坐下',down:'趴下',rise:'坐姿起身'}
const postures=Object.keys(labels)
ConsoleUI.actions(postures.map(id=>({id,label:labels[id]})),id=>{
 if(fresh()&&!gate?.paused&&ControlManager.allowsStart(Go2Providers.robotState(gate),false)&&gate.clear.includes(id))send(id)
})
let denied='',deniedUntil=0
$('lock').onclick=()=>{if(gate?.owned)stopTrial();else if(fresh()&&gate?.profile==='go2-v4'&&gate.live&&!gate.fault&&!gate.busy&&gate.takeover===false&&gate.clear.length)send('arm')}
setInterval(()=>{
 const online=socket?.readyState===1&&gate&&performance.now()-heard<500
 const status=$('gate')
 const idleReason=gate?.reason==='停止并锁定'?'':gate?.reason
 const enableLabel=gate?.nav_enabled?'启用驾驶与导航':'启用键盘'

 status.textContent=online
  ? ['控制桥在线',gate.fault||(!gate.live?'预检':gate.owned?(gate.paused?'等待焦点或数据恢复':gate.reason==='数据暂不可用，等待恢复'?'连接已恢复':gate.reason):gate.busy?'其他窗口控制中':idleReason||'未启用')].join(' · ')
  : '控制桥离线 · 请用实体遥控器'
 status.style.color=online&&!gate.fault?'var(--lime)':'#ffc373'
 const compatible=online&&gate.profile==='go2-v4'
 const ok=compatible&&fresh()&&gate.live&&!gate.fault&&gate.takeover===false
 for(const id of postures)$(id).disabled=!ok||gate.paused||!ControlManager.allowsStart(Go2Providers.robotState(gate),false)||!gate.clear.includes(id)
 for(const cap of caps){
   const code=cap.dataset.code||('Key'+cap.textContent)
   cap.classList.toggle('on',gate?.action===directions[code])
 }
 for(const id of ['normal','fast']){
   if(compatible&&gate.speeds?.[id]){
     const [v,w]=gate.speeds[id]
     ConsoleUI.gear($(id),v,w)
   }
   $(id).disabled=!compatible||!gate.live||gate.busy
   $(id).setAttribute('aria-pressed',String(!!online&&gate.gear===id))
 }
 if(navFeedback&&!selection)note.textContent=navFeedback
 if(!gate?.owned&&gate?.busy&&!selection&&!navFeedback)note.textContent='其他窗口持有控制权 · 本窗口仅测量'
 $('state').textContent=gate?.action==='nav'?'MPPI 导航':gate?.resting?'停车中':gate?.owned?'已启用':gate?.takeover?'已接管':'未启用'
 $('link').textContent=!online?'真机 · 控制离线':gate.live?(gate.nav_enabled?'真机 · MPPI':'真机 · 键盘驾驶'):'真机 · 预检'
 $('lock').textContent=gate?.owned?(gate.sticky?'退出驾驶与导航':'停止并锁定'):enableLabel
 $('lock').disabled=!gate?.owned&&(!ok||gate.busy||!gate.clear.length)
 $('stop').disabled=!online||!gate.live
 $('hint').textContent=compatible&&gate.timed_ms===2500?'按一次走一步 · Shift 定时 2.5 秒':'点按一步 · 定时未连接'
 $('result').textContent=!online?'控制桥离线，画面与地图独立运行':!compatible?'控制桥版本不匹配，需配套更新至 go2-v4':gate.fault||(
   !gate.owned&&gate.busy?'另一窗口正在控制':!focused()?'请点击「聚焦控制台」':!fresh()?'请检查接管状态、相机和地图':
   gate.owned&&gate.paused?'控制暂停 · 等待连接恢复':gate.action?gate.reason:gate.resting?'正在停车，请稍候':!gate.standing?'未确认站姿，禁止移动':
   !gate.owned?(idleReason?idleReason+' · ':'')+($('lock').disabled?'暂不可启用':'请点击右上角「'+enableLabel+'」'):denied&&performance.now()<deniedUntil?denied:
   gate.reason==='已到达'?'已到达':!gate.clear.includes('forward')?'W 前方有障碍或未知区域':'就绪 · 按 WASDQE · 空格停车')
 send(gate?.owned&&!ok?(gate.sticky?'pause':'stop'):'ping')
},100)
