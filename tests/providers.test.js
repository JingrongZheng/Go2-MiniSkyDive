const test=require('node:test');
const assert=require('node:assert/strict');
const {BevProvider,AlignedFrameProvider,robotState,odomGoal}=require('../robot_bridge/providers');
const RGBD=require('../core/rgbd');
const ControlManager=require('../core/control');
const {NavigationExecutor}=require('../core/navigation');

function fixture(yaw=0){
  const d={x:1.25,y:-.35,yaw,center:[30.5,30.5],stamp:1,skew:0,grid:Array(3600).fill(0)};
  const bev=new BevProvider(),camera=new AlignedFrameProvider();
  bev.update(d,5);
  const frame={id:3,depthId:3,time:5,pose:'站立',odom:d,rgb:{width:9,height:7},
    depth:new Float32Array(63).fill(1),intrinsics:{w:9,h:7,cx:4,cy:3,fx:5,fy:4},
    bodyFromCamera:[0,0,1,.2,-1,0,0,0,0,-1,0,.5],groundTolerance:.01};
  camera.publish(frame);
  const p={...bev.position,pose:'站立'};
  const preview=()=>RGBD.preview(camera.read(),3,[.75,5/6,.75,5/6],p,bev.read(),10);
  return {bev,camera,frame,d,p,preview};
}
test('aligned frame, translated optical center and yaw map right to odom',()=>{
  for(const yaw of [0,Math.PI/2,117*Math.PI/180,-Math.PI/3]){
    const {preview,d}=fixture(yaw);
    const g=odomGoal(preview().goal);
    assert.ok(Math.abs(g.x-d.x-1.2*Math.cos(yaw)-.4*Math.sin(yaw))<1e-7);
    assert.ok(Math.abs(g.y-d.y-1.2*Math.sin(yaw)+.4*Math.cos(yaw))<1e-7);
  }
});
test('NX map conversion rejects unsafe cells and duplicate stamps cannot refresh data',()=>{
  const {bev,d,preview}=fixture();
  assert.ok(preview().goal);
  assert.equal(bev.update(d,100),false);
  assert.equal(bev.read().time,5);
  for(const cost of [128,254,255]){
    d.grid[26*60+42]=cost;
    d.stamp++;
    bev.update(d,6);
    assert.ok(!preview().goal);
  }
  assert.throws(()=>bev.update({...d,center:[NaN,30]},7));
});
test('unaligned, absent and uncalibrated depth are rejected',()=>{
  const {camera,frame}=fixture();
  for(const bad of [{depthId:4},{bodyFromCamera:null},{depth:new Float32Array(2)},{groundTolerance:NaN}]){
    assert.throws(()=>camera.publish({...frame,...bad}));
  }
  const k={w:640,h:352};
  assert.equal(RGBD.pixel(320,20,640,480,k,'contain'),null);
  assert.deepEqual(RGBD.pixel(320,240,640,480,k,'contain'),[320,176]);
});
test('start rules cover takeover, ownership, posture and rest independent of watchdog telemetry',()=>{
  const g={profile:'go2-v4',live:true,owned:true,standing:true,resting:false,takeover:false,brake:false};
  const can=patch=>ControlManager.allowsStart(robotState({...g,...patch}),true);
  assert.ok(can({}));
  for(const patch of [{profile:'old'},{owned:false},{takeover:true},{standing:false},{resting:true},{action:'sit'},{fault:'lost'}])assert.ok(!can(patch));
});
test('shared navigation accepts a converted NX observation with a test backend',()=>{
  const {bev,p,preview}=fixture(),g=preview().goal;
  let status,steps=0;
  const executor=new NavigationExecutor({costmap:bev,state:p,stop:s=>{status=s;executor.task=null},
    backend:{reachable:()=>true,submit:()=>true,advance:()=>{steps++}}});
  executor.command('导航:'+g.x+':'+g.y,10);
  executor.step(20);
  assert.equal(steps,1);
  executor.step(500);
  assert.match(status,/过期/);
  assert.equal(steps,1);
});

test('remote cancel retains ownership through late acknowledgement and stale feedback',()=>{
  const {bev,p,preview}=fixture(),goal=preview().goal;
  const calls=[];
  let ack=null;
  const state={isStanding:true,isStationary:true,fresh:true};
  const backend={
    reachable:()=>true,
    submit(id,xy,replace){calls.push([id,replace]);return true},
    requestStop(id){calls.push(['cancel',id]);return false},
    stopAcknowledged:id=>ack===id,
    advance(){throw new Error('must not advance a cancelling task')}
  };
  const nav=new NavigationExecutor({state:p,costmap:bev,backend,stop:m=>manager.stop(m)});
  const drive={accepts:n=>n==='W',requiresStanding:()=>true,command:()=>calls.push('drive')};
  const manager=new ControlManager({read:()=>state},{navigation:nav,drive},{finish:m=>calls.push(m)});
  manager.command('导航:'+goal.x+':'+goal.y,10);
  manager.command('改目标:'+goal.x+':'+goal.y+':1',11);
  manager.command('停止',12);
  manager.command('停止',13);
  manager.command('改目标:1:1:1',14);
  for(const [id,fresh,still] of [[0,true,true],[1,false,true],[1,true,false]]){
    ack=id;Object.assign(state,{fresh,isStationary:still});
    manager.step(20);
    manager.command('W',21);
    assert.equal(manager.active,nav);
  }
  assert.deepEqual(calls,[[1,false],[1,true],['cancel',1]]);
  state.isStationary=true;
  manager.step(25);
  assert.equal(manager.active,null);
  assert.equal(calls.at(-1),'导航已取消');
  manager.command('W',26);
  assert.equal(calls.at(-1),'drive');
});

test('D435 downward elevation, base height and FOV use the same mount',()=>{
  const {cameraTransform,cameraCone}=require('../robot_bridge/providers');
  const odom={height:.32,level_rotation:[[1,0,0],[0,1,0],[0,0,1]]};
  const m=cameraTransform(odom);
  assert.equal(m[3],.30);
  assert.ok(Math.abs(m[11]-.418)<1e-9);
  assert.ok(Math.abs(m[10]+Math.sin(10.4*Math.PI/180))<1e-8);
  assert.ok(m[9]<0&&m[1]<0&&m[4]===-1);
  const [left,origin,right]=cameraCone({cx:320,fx:500,width:640},odom);
  assert.deepEqual(origin,[.30,0]);
  assert.ok(left[1]>0&&right[1]<0);
  assert.deepEqual(cameraTransform({height:.32}),m);
  assert.throws(()=>cameraTransform({}));
  const tilted=cameraTransform({...odom,level_rotation:[[0,0,1],[0,1,0],[-1,0,0]]});
  assert.deepEqual(tilted,m);
});

test('calibration rejects holes and maps the median sample without a costmap snap',()=>{
  const {measureBox}=require('../robot_bridge/providers');
  const f={x:1,y:2,a:Math.PI/2,intrinsics:{w:21,h:21,fx:10,fy:10,cx:10,cy:10},
    depth:new Float32Array(441).fill(1),bodyFromCamera:[0,0,1,.30,-1,0,0,0,0,-1,0,.42]};
  f.depth[14*21+15]=8;
  const hit=measureBox(f,[11,10],[19,18]);
  assert.ok(Math.abs(hit.forward-1.3)<1e-6&&hit.left<0);
  assert.ok(Math.abs(hit.x-2.3)<1e-6&&hit.y>2);
  assert.ok(Math.abs(hit.height-.02)<.101);
  f.depth.fill(0);
  assert.equal(measureBox(f,[11,10],[19,18]),null);
});

test('slow stationary drag revalidates on a fresh pair without transferring a moved target',()=>{
  const {resolveDrag}=require('../robot_bridge/providers');
  const f={time:0,x:1,y:2,a:0,intrinsics:{w:41,h:41,fx:100,fy:100,cx:20,cy:0},
    depth:new Float32Array(1681).fill(1),bodyFromCamera:[0,0,1,.3,-1,0,0,0,0,-1,0,.2]};
  const newer={...f,time:2000}
  const resolve=(g,moving=false)=>resolveDrag(f,g,[4,4],[36,36],2400,moving)
  assert.equal(resolve(newer).frame,newer)
  assert.ok(resolve(newer,true).error)
  assert.ok(resolve({...newer,x:1.1}).error)
  assert.ok(resolve({...newer,depth:new Float32Array(1681).fill(2)}).error)
  assert.ok(resolve({...newer,time:100}).error)
  for(let i=0;i<41*41;i++)if(i%41>=14&&i%41<=26)f.depth[i]=0
  assert.ok(resolve(newer).hit)
})

test('heading-up BEV maps left, behind and unknown cells in odometry',()=>{
 const {mapPoint}=require('../robot_bridge/providers')
 const d={yaw:Math.PI/2,x:2,y:3,center:[30,30],grid:Array(3600).fill(0)}
 assert.equal(mapPoint(d,200,300).x,1)
 assert.equal(mapPoint(d,300,400).y,2)
 d.grid[40*60+30]=128
 assert.equal(mapPoint(d,300,200).cost,128)
 assert.equal(mapPoint(d,300,0).cost,255)
})
