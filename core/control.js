// The active executor retains ownership while a remote stop is unconfirmed.
class ControlManager {
  static allowsStart(state,requiresStanding){
    return state.fresh!==false&&!state.locked&&!state.taken&&state.isStationary&&(!requiresStanding||state.isStanding);
  }
  constructor(robotState,executors,plant){
    this.plant=plant;
    this.robotState=robotState;
    this.executors=executors;
    this.active=null;
  }
  get task(){return this.active?.task??null}
  stop(message){
    if(this.pendingStop)return;
    if(this.active?.task&&this.active.requestStop){
      const id=this.active.task.id;
      this.pendingStop={id,message};
      if(this.active.requestStop(id)!==true)return;
    }
    this.finish(message);
  }
  finish(message){
    this.pendingStop=null;
    if(this.active)this.active.task=null;
    this.active=null;
    this.plant.finish(message);
  }
  command(name,now){
    const state=this.robotState.read();
    if(this.active?.interruptible===false){
      if(['停止','锁定','接管','释放'].includes(name)){
        this.plant.lock(name);
        this.active.inhibit();
      }
      return;
    }
    if(['接管','释放','锁定'].includes(name)){
      this.plant.lock(name);
      return this.stop('自动动作已取消');
    }
    if(this.pendingStop)return;
    if(name==='解锁'){
      if(!state.taken)this.plant.unlock();
      return;
    }
    if(name==='停止'||name==='取消导航'){
      if(this.active===this.executors.navigation)return this.stop('导航已取消');
      if(name==='停止')this.stop('已停止');
      return;
    }
    if(state.locked||state.taken)return;
    const target=Object.values(this.executors).find(e=>e.accepts(name));
    if(!target)return;
    if(this.active){
      if(target!==this.active||!target.canUpdate?.(name))return;
      if(target.requiresStanding(name)&&!state.isStanding)return;
    }else if(!ControlManager.allowsStart(state,target.requiresStanding(name)))return;
    this.active=target;
    try{
      target.command(name,now);
    }finally{
      this.active=target.task?target:null;
    }
  }
  step(now){
    if(!this.pendingStop)return this.active?.step(now);
    const {id,message}=this.pendingStop;
    const state=this.robotState.read();
    if(this.active.stopAcknowledged(id)===true&&state.fresh===true&&state.isStationary===true)
      this.finish(message);
  }
}
if(typeof module!=='undefined')module.exports=ControlManager;
