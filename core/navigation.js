const Go2Navigation=(()=>{
  const cell=v=>Math.floor(v*10+1e-9);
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
    if(data?.length!==3600||![left,top].every(Number.isInteger))return '地图无效';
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

  class NavigationExecutor {
    constructor({costmap,backend,state,stop}){
      this.costmap=costmap;
      this.backend=backend;
      this.state=state;
      this.stop=stop;
    }
    task=null;
    serial=0;
    get latest(){return this.costmap.read()}
    requiresStanding(){return true}
    requestStop(id){
      this.state.message='等待导航停止确认';
      const stopped=this.backend.requestStop(id);
      return this.backend.synchronous===true&&stopped===true;
    }
    stopAcknowledged(id){return this.backend.stopAcknowledged(id)}
    accepts(name){return name.startsWith('导航:')||name.startsWith('改目标:')}
    canUpdate(name){return name.startsWith('改目标:')}
    command(name,now){
      const s=this.state;
      const [verb,u,v,id]=name.split(':');
      if(verb==='改目标'&&(!this.task||this.task.id!==Number(id)))return;
      if(!u?.trim()||!v?.trim())return;
      const nav={x:Number(u),y:Number(v)};
      const g=this.latest;
      if(!validMap(g,now))return this.stop('地图过期');
      const reason=goalRejection(g,nav.x,nav.y);
      const reject=why=>{
        if(this.task){s.message='改目标失败，继续原导航 · '+why;return}
        this.stop('拒绝导航 · '+why);
      };
      if(reason)return reject(reason);
      if(Math.hypot(nav.x-s.x,nav.y-s.y)<arrivalRadius)return this.stop('已到达');
      if(!this.backend.reachable(g,s,nav))return reject('路径不可达');
      const taskId=this.task?.id??++this.serial;
      if(this.backend.submit(taskId,{...nav},!!this.task)!==true)return reject('后端未接受目标');
      if(this.task){
        this.task.nav=nav;
        this.task.retargeted=true;
        s.message='导航中 · 已更新目标';
      }else{
        this.task={nav,id:taskId,start:now,last:now};
        s.action='导航';s.message='导航中';
      }
      s.navigation={id:this.task.id,...nav};
      return;
    }
    step(now){
      const p=this.task,s=this.state;
      const grid=this.latest;
      if(!validMap(grid,now))return this.stop('导航中止 · 地图过期');
      if(now-p.start>45000)return this.stop('导航超时');
      const reason=goalRejection(grid,p.nav.x,p.nav.y);
      if(reason)return this.stop('导航受阻 · '+reason);
      const status=this.backend.advance(grid,s,p,now);
      if(status)this.stop(status);
    }
  }
  function validMap(grid,now){
    const age=now-grid?.time;
    return age>=0&&age<=400;
  }
  return {costAt,rejection,arrivalRadius,goalRejection,NavigationExecutor};
})();
if(typeof module!=='undefined')module.exports=Go2Navigation;
