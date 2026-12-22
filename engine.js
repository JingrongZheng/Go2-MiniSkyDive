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
  ['↶','左转 15°',0,0,-15],['↑','前进 20cm',.2],['↷','右转 15°',0,0,15],
  ['←','左移 20cm',0,-.2],['■','停止'],['→','右移 20cm',0,.2],
  ['↰','左转 90°',0,0,-90],['↓','后退 10cm',-.1],['↱','右转 90°',0,0,90]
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

function scan({x,y,a}){
  const beams=[];
  for(let i=0;i<360;i++){
    const angle=a+i*Math.PI/180,dx=Math.sin(angle),dy=-Math.cos(angle);
    let d=.01;
    while(d<5 && freeAt(x+d*dx,y+d*dy))d+=.01;
    beams.push([angle,d,d<5]);
  }
  return beams;
}

class Simulator {
  state={x:6.5,y:8.3,a:0,pose:'站立',gear:0,locked:false,taken:false,
    action:'',message:'模拟器已就绪'};
  grid=new Costmap();
  stop(message){
    this.task=null;
    Object.assign(this.state,{action:'',message});
  }
  command(name,now){
    const s=this.state;
    if(this.task?.phases && ['停止','锁定','接管','释放'].includes(name)){
      s.locked=true;
      if(name==='接管'||name==='释放')s.taken=name==='接管';
      this.task.inhibited=true;
      s.message='已禁止新指令 · 表演继续';
      return;
    }
    if(this.task?.phases)return;
    if(name==='停止')return this.stop('已停止');
    if(name==='接管'||name==='释放'||name==='锁定'){
      s.locked=true;
      if(name!=='锁定')s.taken=name==='接管';
      return this.stop('自动动作已取消');
    }
    if(name==='解锁'&&!s.taken){
      s.locked=false;
      return;
    }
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
      const speed=[.15,.30][s.gear],omega=[.35,.70][s.gear];
      const hold=kind==='按住';
      const seconds=hold?Infinity:1;
      this.task={drive:true,hold,last:now,until:now+(hold?300:seconds*1000),
        vx:speed*(f*Math.sin(s.a)+l*Math.cos(s.a)),
        vy:speed*(-f*Math.cos(s.a)+l*Math.sin(s.a)),omega:t*omega};
      s.action=label;
      s.message=label+' · '+(hold?'持续':seconds+' s');
      return;
    }
    if(this.task||s.locked)return;
    if(name==='慢速'||name==='常速'){s.gear=Number(name==='常速');return}
    const move=moves.find(m=>m[1]===name),phases=gestures.find(g=>g[0]===name)?.[1];
    if(!poses.includes(name)&&(!(move||phases)||s.pose!=='站立'))return;
    const [,,f=0,l=0,t=0]=move||[];
    const da=t*Math.PI/180,dx=f*Math.sin(s.a)+l*Math.cos(s.a),dy=-f*Math.cos(s.a)+l*Math.sin(s.a);
    const seconds=Math.abs(da)/[.35,.7][s.gear]||Math.hypot(f,l)/[.15,.30][s.gear]||.8*(phases?.length||1);
    this.task={start:now,seconds,dx,dy,da,x:s.x,y:s.y,a:s.a,phases};
    s.action=s.message=name;
    this.step(now);
  }
  step(now){
    const p=this.task,s=this.state;
    if(!p)return;
    if(p.drive){
      const end=Math.min(now,p.until);
      while(p.last<end){
        const dt=Math.min(50,end-p.last)/1000;
        const x=s.x+p.vx*dt,y=s.y+p.vy*dt;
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
    for(const i of [-.28,.28])for(const j of [-.28,.28])
      if(!freeAt(x+i,y+j))return this.stop('遇到障碍，已停止');
    Object.assign(s,{x,y,a:p.a+p.da*f});
    if(f===1){
      if(poses.includes(s.action))s.pose=s.action;
      this.stop(s.action+' · 已完成');
    }else if(p.phases&&!p.inhibited)s.message=s.action+' · '+p.phases[Math.floor(f*p.phases.length)];
  }
  frame(now){
    const {x,y}=this.state;
    return this.grid.update(x,y,now,scan(this.state));
  }
}
if(typeof module!=='undefined')module.exports={Simulator,Costmap};
