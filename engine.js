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
const gestures=[
  ['打招呼', ['抬爪','挥爪','收爪']],
  ['点头', ['低头','回正']],
  ['伸懒腰', ['前腿下压','舒展','起身','回正']]
];
const moves=[
  ['↶','左转 15°',0,0,-15],['↑','前进 30cm',.3],['↷','右转 15°',0,0,15],
  ['←','左移 20cm',0,-.2],['■','停止'],['→','右移 20cm',0,.2],
  ['↰','左转 90°',0,0,-90],['↓','后退 30cm',-.3],['↱','右转 90°',0,0,90]
];
const directions={
  W:['前进',1,0,0],S:['后退',-1,0,0],A:['左转',0,0,-1],
  D:['右转',0,0,1],Q:['左移',0,-1,0],E:['右移',0,1,0]
};
const poses=['站立','坐下','趴下'];
// Stabilize axis-aligned rays on cell boundaries (cos(pi/2) is not exactly zero).
const cell=v=>Math.floor(v*10+1e-9);
const origin=v=>cell(v)-30;
const freeAt=(x,y)=>map[Math.floor(y)]?.[Math.floor(x)]===' ';

// Odom-aligned window. Only ray endpoints and traversed cells enter memory.
class Costmap {
  memory=new Map();
  update(x,y,now,beams){
    const left=origin(x),top=origin(y);
    const key=(i,j)=>i+','+j;
    for(const [k,p] of this.memory){
      if(now-p.time>3000 || p.i<left || p.i>=left+60 || p.j<top || p.j>=top+60)
        this.memory.delete(k);
    }
    for(const [angle,range,hit] of beams){
      const dx=Math.sin(angle),dy=-Math.cos(angle);
      for(let d=0;;d+=.04){
        const end=d>=range,r=Math.min(d,range);
        const i=cell(x+r*dx),j=cell(y+r*dy);
        if(i<left||j<top||i>=left+60||j>=top+60)break;
        const k=key(i,j),prev=this.memory.get(k);
        if(prev?.time!==now || !prev.hit)
          this.memory.set(k,{i,j,time:now,hit:end&&hit});
        if(end)break;
      }
    }
    const grid=new Uint8Array(3600).fill(255);
    for(const p of this.memory.values())grid[(p.j-top)*60+p.i-left]=p.hit?254:0;
    for(let n=0;n<3600;n++)if(grid[n]===254){
      for(let j=-3;j<=3;j++)for(let i=-3;i<=3;i++){
        const m=n+j*60+i;
        if(n%60+i<0||n%60+i>=60||m<0||m>=3600||grid[m]>=254)continue;
        const dist=Math.hypot(i,j);
        if(dist<=3)grid[m]=Math.max(grid[m],250-Math.round(dist*45));
      }
    }
    return grid;
  }
}

// A moving training target, shared by the simulated camera, lidar and physics.
function targetRange(target,x,y,dx,dy){
  if(!target)return Infinity;
  const u=target.x-x,v=target.y-y,t=u*dx+v*dy;
  const h=.22**2-(u*dy-v*dx)**2;
  return t>0&&h>=0?t-Math.sqrt(h):Infinity;
}
function wander(target,robot,now){
  const dt=Math.min(.2,Math.max(0,(now-target.time)/1000));
  target.time=now;
  if(now>=target.turn){
    target.angle+=(Math.random()-.5)*2.4;
    target.turn=now+1500+Math.random()*2400;
  }
  const x=target.x+.21*dt*Math.cos(target.angle),y=target.y+.21*dt*Math.sin(target.angle);
  if(Math.hypot(x-robot.x,y-robot.y)<.85||
    [-.26,.26].some(i=>[-.26,.26].some(j=>!freeAt(x+i,y+j)))){
    target.angle+=Math.PI*.75;return;
  }
  Object.assign(target,{x,y});
}
function scan({x,y,a},target){
  const beams=[];
  for(let i=0;i<360;i++){
    const angle=a+i*Math.PI/180,dx=Math.sin(angle),dy=-Math.cos(angle);
    let d=.01;
    while(d<5 && freeAt(x+d*dx,y+d*dy))d+=.01;
    d=Math.min(d,targetRange(target,x,y,dx,dy));
    beams.push([angle,d,d<5]);
  }
  return beams;
}

// World-aligned cells. Only observed, zero-cost cells may be traversed.
function costAt(data,left,top,x,y){
  const i=cell(x)-left,j=cell(y)-top;
  return i>=0&&i<60&&j>=0&&j<60?data[j*60+i]:255;
}
function rejection(cost){
  if(cost===255)return '未知区域';
  if(cost===254)return '障碍物';
  return cost?'安全膨胀区':'';
}

// Inflation already covers the robot. Keep the entire arrival tolerance clear.
const arrivalRadius=.05;
function goalRejection({data,left,top},x,y){
  if(!Number.isFinite(x)||!Number.isFinite(y))return '目标无效';
  const center=rejection(costAt(data,left,top,x,y));
  if(center)return center;
  const u=x*10-left,v=y*10-top,r=arrivalRadius*10;
  for(let j=Math.floor(v-r);j<=Math.floor(v+r);j++){
    for(let i=Math.floor(u-r);i<=Math.floor(u+r);i++){
      const dx=Math.max(i-u,0,u-i-1),dy=Math.max(j-v,0,v-j-1);
      if(dx*dx+dy*dy>=r*r)continue;
      const cost=i<0||i>=60||j<0||j>=60?255:data[j*60+i];
      if(cost!==0)return '落点过近 · '+rejection(cost);
    }
  }
  return '';
}

// Simulator only: find a free path, then select the furthest visible waypoint.
function waypoint(grid,s,goal){
  const {data,left,top}=grid;
  const free=(x,y)=>costAt(data,left,top,x,y)===0;
  if(!free(s.x,s.y)||!free(goal.x,goal.y))return null;
  function visible(x,y){
    const steps=Math.ceil(Math.hypot(x-s.x,y-s.y)/.02);
    for(let k=1;k<steps;k++){
      if(!free(s.x+(x-s.x)*k/steps,s.y+(y-s.y)*k/steps))return false;
    }
    return true;
  }
  if(visible(goal.x,goal.y))return goal;
  const index=p=>(cell(p.y)-top)*60+cell(p.x)-left;
  const start=index(s),end=index(goal),queue=[start];
  const prev=new Int16Array(3600).fill(-1);
  prev[start]=start;
  for(let k=0;k<queue.length&&prev[end]<0;k++){
    const n=queue[k];
    for(const m of [n-60,n+60,n-1,n+1]){
      if(Math.abs(m%60-n%60)>1||data[m]!==0||prev[m]!==-1)continue;
      prev[m]=n;
      queue.push(m);
    }
  }
  if(prev[end]<0)return null;
  for(let n=end;n!==start;n=prev[n]){
    const x=(left+n%60+.5)/10,y=(top+Math.floor(n/60)+.5)/10;
    if(visible(x,y))return {x,y};
  }
  return null;
}

const Manager=typeof module!=='undefined'?require('./core/control'):ControlManager;

class PoseProvider {
  constructor(state){this.state=state}
  read(){const {x,y,a}=this.state;return {x,y,a}}
}
class RobotStateProvider {
  constructor(state){this.state=state}
  read(){
    const {pose,locked,taken,action}=this.state;
    // Simulated motion stops synchronously. Do not infer this on hardware.
    return {pose,locked,taken,action,isStanding:pose==='站立',isStationary:!action};
  }
}
class SimPlant {
  constructor(state){this.state=state}
  lock(name){
    this.state.locked=true;
    if(name==='接管'||name==='释放')this.state.taken=name==='接管';
  }
  unlock(){this.state.locked=false}
  finish(message){delete this.state.navigation;Object.assign(this.state,{action:'',message})}
}
class CostmapProvider {
  grid=new Costmap();
  constructor(pose){this.pose=pose}
  update(now,target){
    const p=this.pose.read();
    const data=this.grid.update(p.x,p.y,now,scan(p,target));
    this.latest={data,left:origin(p.x),top:origin(p.y),time:now};
    return data;
  }
  read(){return this.latest}
}

// Simulator adapters write the simulated plant. Only one owns a task.
class SimExecutor {
  constructor(sim){this.sim=sim}
  get state(){return this.sim.state}
  touchesTarget(x,y){
    const t=this.state.target;
    return t&&Math.hypot(t.x-x,t.y-y)<.64;
  }
  get latest(){return this.sim.providers.costmap.read()}
  task=null;
  stop(message){this.sim.control.stop(message)}
  requiresStanding(){return true}
}
class NavigationExecutor extends SimExecutor {
  serial=0;
  accepts(name){return name.startsWith('导航:')||name.startsWith('改目标:')}
  canUpdate(name){return name.startsWith('改目标:')}
  command(name,now){
    const s=this.state;
    const [verb,u,v,id]=name.split(':');
    if(verb==='改目标'&&(!this.task||this.task.id!==Number(id)))return;
    const nav={x:Number(u),y:Number(v)};
    const g=this.latest;
    if(!g||now-g.time>400)return this.stop('地图过期');
    const reason=goalRejection(g,nav.x,nav.y);
    const reject=why=>{
      if(this.task){s.message='改目标失败，继续原导航 · '+why;return}
      this.stop('拒绝导航 · '+why);
    };
    if(reason)return reject(reason);
    if(Math.hypot(nav.x-s.x,nav.y-s.y)<arrivalRadius)return this.stop('已到达');
    if(!waypoint(g,s,nav))return reject('路径不可达');
    if(this.task){
      this.task.nav=nav;
      this.task.retargeted=true;
      s.message='导航中 · 已更新目标';
    }else{
      this.task={nav,id:++this.serial,start:now,last:now};
      s.action='导航';s.message='导航中';
    }
    s.navigation={id:this.task.id,...nav};
    return;
  }
  step(now){
    const p=this.task,s=this.state;
    if(now-this.latest.time>400)return this.stop('导航中止 · 地图过期');
    if(now-p.start>45000)return this.stop('导航超时');
    const reason=goalRejection(this.latest,p.nav.x,p.nav.y);
    if(reason)return this.stop('导航受阻 · '+reason);
    const point=waypoint(this.latest,s,p.nav);
    if(!point)return this.stop('导航受阻');
    const dt=Math.min(.1,(now-p.last)/1000);
    p.last=now;
    const dx=point.x-s.x,dy=point.y-s.y;
    const error=Math.atan2(dx,-dy)-s.a;
    const turn=Math.atan2(Math.sin(error),Math.cos(error));
    s.a+=Math.sign(turn)*Math.min(Math.abs(turn),.5*dt);
    // Steer through small corrections, but pivot for a large change of course.
    const limit=p.retargeted ? .52 : .08;
    if(Math.abs(turn)>limit)return;
    const d=Math.min(.30*dt*Math.cos(turn),Math.hypot(dx,dy));
    const x=s.x+d*Math.sin(s.a),y=s.y-d*Math.cos(s.a);
    if(costAt(this.latest.data,this.latest.left,this.latest.top,x,y)!==0)
      return this.stop('导航受阻');
    if(this.touchesTarget(x,y))return this.stop("移动障碍，已停止");
    for(const i of [-.28,.28])for(const j of [-.28,.28])
      if(!freeAt(x+i,y+j))return this.stop('导航受阻');
    s.x=x;s.y=y;
    if(Math.hypot(p.nav.x-x,p.nav.y-y)<arrivalRadius)this.stop('已到达');
    return;
  }
}
class ActionExecutor extends SimExecutor {
  get interruptible(){return !this.task?.phases}
  accepts(name){return poses.includes(name)||gestures.some(([label])=>label===name)}
  requiresStanding(name){return !poses.includes(name)}
  inhibit(){
    this.task.inhibited=true;
    this.state.message='已禁止新指令 · 表演继续';
  }
  command(name,now){
    const phases=gestures.find(([label])=>label===name)?.[1];
    this.task={start:now,seconds:.8*(phases?.length||1),phases};
    this.state.action=this.state.message=name;
    this.step(now);
  }
  step(now){
    const p=this.task,s=this.state;
    const f=Math.min(1,(now-p.start)/(1000*p.seconds));
    if(f===1){
      if(poses.includes(s.action))s.pose=s.action;
      this.stop(s.action+' · 已完成');
    }else if(p.phases&&!p.inhibited)s.message=s.action+' · '+p.phases[Math.floor(f*p.phases.length)];
  }
}
class DriveExecutor extends SimExecutor {
  static gears=[
    {name:'常速',linear:.25,angular:.30},
    {name:'快速',linear:.40,angular:.60}
  ];
  static timedSeconds=2.5;
  accepts(name){
    return ['松开','续按','常速','快速'].includes(name)||moves.some(m=>m[1]===name)||
      /^(点按|按住|定时):[WASDQE]$/.test(name);
  }
  requiresStanding(name){return !['常速','快速'].includes(name)}
  canUpdate(name){return this.task.hold&&['松开','续按'].includes(name)}
  command(name,now){
    const s=this.state;
    // Leased movement is independent of the WebSocket heartbeat.
    if(name==='松开'){
      if(this.task?.hold){
        this.step(now);
        if(this.task?.hold)this.stop('已松开');
      }
      return;
    }
    if(name==='续按'){
      if(this.task?.hold && now<this.task.until)this.task.until=now+300;
      return;
    }
    const tap=/^点按:([WASDQE])$/.exec(name);
    if(tap)name=moves.find(m=>m[1].startsWith(directions[tap[1]][0])&&Math.abs(m[4])!==90)[1];
    const input=/^(按住|定时):([WASDQE])$/.exec(name);
    if(input&&!s.locked&&s.pose==='站立'&&(!this.task||this.task.drive)){
      if(this.task)this.step(now);
      const [,kind,key]=input;
      const [label,f,l,t]=directions[key];
      const {linear:speed,angular:omega}=DriveExecutor.gears[s.gear];
      const hold=kind==='按住';
      const seconds=hold?Infinity:DriveExecutor.timedSeconds;
      this.task={drive:true,hold,last:now,until:now+(hold?300:seconds*1000),
        vx:speed*(f*Math.sin(s.a)+l*Math.cos(s.a)),
        vy:speed*(-f*Math.cos(s.a)+l*Math.sin(s.a)),omega:t*omega};
      s.action=label;
      s.message=label+' · '+(hold?'持续':seconds+' s');
      return;
    }
    if(this.task||s.locked)return;
    const gear=DriveExecutor.gears.findIndex(g=>g.name===name);
    if(gear>=0){s.gear=gear;return}
    const move=moves.find(m=>m[1]===name);
    if(!move)return;
    const [,,f=0,l=0,t=0]=move||[];
    const da=t*Math.PI/180,dx=f*Math.sin(s.a)+l*Math.cos(s.a),dy=-f*Math.cos(s.a)+l*Math.sin(s.a);
    const {linear,angular}=DriveExecutor.gears[s.gear];
    const seconds=Math.abs(da)/angular||Math.hypot(f,l)/linear;
    this.task={start:now,seconds,dx,dy,da,x:s.x,y:s.y,a:s.a};
    s.action=s.message=name;
    this.step(now);
  }
  step(now){
    const p=this.task,s=this.state;
    if(p.drive){
      const end=Math.min(now,p.until);
      while(p.last<end){
        const dt=Math.min(50,end-p.last)/1000;
        const x=s.x+p.vx*dt,y=s.y+p.vy*dt;
        if(this.touchesTarget(x,y))return this.stop("移动障碍，已停止");
        for(const i of [-.28,.28])for(const j of [-.28,.28])
          if(!freeAt(x+i,y+j))return this.stop('遇到障碍，已停止');
        s.x=x;s.y=y;s.a+=dt*p.omega;
        p.last=Math.min(end,p.last+50);
      }
      if(now>=p.until)this.stop(p.hold?'长按超时，已停止':'动作完成');
      return;
    }
    const f=Math.min(1,(now-p.start)/(1000*p.seconds));
    const x=p.x+p.dx*f,y=p.y+p.dy*f;
    if(this.touchesTarget(x,y))return this.stop("移动障碍，已停止");
    for(const i of [-.28,.28])for(const j of [-.28,.28])
      if(!freeAt(x+i,y+j))return this.stop('遇到障碍，已停止');
    Object.assign(s,{x,y,a:p.a+p.da*f});
    if(f===1)this.stop(s.action+' · 已完成');
  }
}

class Simulator {
  state={x:6.5,y:8.3,a:0,pose:'站立',gear:0,locked:false,taken:false,
    action:'',message:'模拟器已就绪'};
  constructor(){
    const pose=new PoseProvider(this.state);
    this.providers={pose,robotState:new RobotStateProvider(this.state),costmap:new CostmapProvider(pose)};
    this.control=new Manager(this.providers.robotState,{
      drive:new DriveExecutor(this),action:new ActionExecutor(this),navigation:new NavigationExecutor(this)
    },new SimPlant(this.state));
  }
  get latest(){return this.providers.costmap.read()}
  get task(){return this.control.task}
  step(now){this.control.step(now)}
  command(name,now){this.control.command(name,now)}
  toggleTarget(now){
    if(this.state.target)delete this.state.target;
    else {
      const {x,y,a}=this.state;
      for(const offset of [0,.45,-.45]){
        const u=x+2.4*Math.sin(a+offset),v=y-2.4*Math.cos(a+offset);
        if(![-.26,.26].some(i=>[-.26,.26].some(j=>!freeAt(u+i,v+j)))){
          this.state.target={x:u,y:v,angle:a,time:now,turn:now+2200};break;
        }
      }
      if(!this.state.target)this.state.message='前方空间不足，无法放置移动物体';
    }
  }
  frame(now){
    if(this.state.target)wander(this.state.target,this.state,now);
    return this.providers.costmap.update(now,this.state.target)
  }
}
if(typeof module!=='undefined')module.exports={Simulator,Costmap,goalRejection};
