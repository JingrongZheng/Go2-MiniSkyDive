const test=require('node:test'),assert=require('node:assert/strict');
const R=require('../core/rgbd');
const {K,planes,surface}=require('../sim/sim-depth');
function fixture(){
  const p={x:6.5,y:8.3,a:0,pose:'站立'};
  const f={...p,id:7,time:10,intrinsics:K,height:.48,depth:planes(.48)};
  const grid={data:new Uint8Array(3600),left:35,top:53};
  const select=(u,v,r=u,b=v)=>R.preview(f,7,[u/959,v/539,r/959,b/539],p,grid,20);
  return {p,f,grid,select};
}
test('metric floor, click, edge and yaw',()=>{
  const {select,p,f}=fixture();
  const g=select(480,429).goal;
  assert.ok(Math.abs(g.y-6.7)<1e-6&&g.x===6.5);
  assert.ok(select(0,539).goal.left>0);
  p.a=f.a=Math.PI/2;
  assert.ok(Math.abs(select(480,429).goal.x-8.1)<1e-6);
});
test('nearest obstacle, depth holes, outliers and invalid regions',()=>{
  const {select,f}=fixture();
  surface(f.depth,480,100,500,1);
  assert.equal(select(480,429).goal,null);
  for(const d of [NaN,0,Infinity,10]){
    f.depth[429*960+480]=d;
    assert.equal(select(480,429).goal,null);
    const g=select(475,425,485,433).goal;
    assert.ok(g.u>=475&&g.u<=485&&g.v>=425&&g.v<=433);
  }
  assert.ok(select(480,50).reason);
  assert.ok(select(490,430,480,420).reason);
});
test('blocked, inflated, unknown and disconnected',()=>{
  const {select,grid}=fixture();
  for(const cost of [128,254,255]){
    grid.data.fill(cost,20*60,21*60);
    assert.ok(select(480,429).reason);
  }
  grid.data.fill(0);
  assert.ok(select(480,429).goal);
  assert.ok(select(480,310).reason);
});
test('moved, stale or mismatched observations',()=>{
  const {p,f,grid}=fixture();
  const check=(id,now)=>R.preview(f,id,[.4,.7,.6,.9],p,grid,now);
  assert.ok(check(7,16000).reason);
  assert.ok(check(8,20).reason);
  p.x+=.01;assert.ok(check(7,20).reason);
});
test('cover crop uses bottom alignment',()=>{
  assert.deepEqual(R.pixel(240,270,480,540,K),[480,270]);
  assert.deepEqual(R.pixel(480,0,960,400,K),[480,140]);
  assert.deepEqual(R.pixel(240,135,480,270,K),[480,270]);
});
test('117 degree camera right target stays on the right through navigation',()=>{
  const {Simulator}=require('../sim/engine');
  const robot=new Simulator(),p=robot.state;
  Object.assign(p,{x:7.86,y:5.93,a:117*Math.PI/180});
  robot.frame(0);
  const f={...p,intrinsics:K,height:.48,depth:planes(.48),id:1,time:0};
  const {goal}=R.preview(f,1,[853/959,425/539,929/959,467/539],p,robot.latest,0);
  assert.ok(goal.left<0&&goal.forward>0);
  robot.command('导航:'+goal.x+':'+goal.y,0);
  robot.step(50);
  assert.ok(p.a>f.a);
  for(let t=100;t<=10000&&robot.task;t+=50){
    if(t%100===0)robot.frame(t);
    robot.step(t);
  }
  assert.equal(p.message,'已到达');
  assert.ok(Math.hypot(p.x-goal.x,p.y-goal.y)<.05);
});

test('cancel mid-route, stay stopped, then navigate from a new frame',()=>{
  const {Simulator}=require('../sim/engine');
  const robot=new Simulator(),p=robot.state;
  function navigate(id,t,u){
    robot.frame(t);
    const frame={...p,id,time:t,intrinsics:K,height:.48,depth:planes(.48)};
    const box=[(u-15)/959,420/539,(u+15)/959,438/539];
    const {goal}=R.preview(frame,id,box,p,robot.latest,t);
    assert.ok(goal);
    robot.command('导航:'+goal.x+':'+goal.y,t);
    assert.equal(p.action,'导航');
    return goal;
  }
  const old=navigate(1,0,480);
  for(let t=50;t<=1000;t+=50){robot.frame(t);robot.step(t)}
  assert.ok(p.y<8.3&&p.y>old.y);
  robot.command('停止',1001);
  assert.equal(p.message,'导航已取消');
  assert.equal(p.action,'');
  const stopped={...p};
  for(let t=1100;t<=2100;t+=100){robot.frame(t);robot.step(t)}
  assert.deepEqual(p,stopped);
  const next=navigate(2,2200,640);
  for(let t=2250;t<=18000&&robot.task;t+=50){robot.frame(t);robot.step(t)}
  assert.equal(p.message,'已到达');
  assert.ok(Math.hypot(p.x-next.x,p.y-next.y)<.05);
  assert.ok(Math.hypot(p.x-old.x,p.y-old.y)>.3);
});
test('inflated cells never appear as selectable, even in a mixed box',()=>{
  const {grid,select}=fixture();
  const n=13*60+30;
  grid.data[n]=115;
  const hit=select(490,429);
  assert.match(hit.reason,/膨胀/);
  assert.deepEqual(hit.region,[]);
  const mixed=select(440,424,530,436);
  assert.ok(mixed.goal);
  assert.ok(!mixed.region.includes(n));
  assert.ok(mixed.region.every(i=>grid.data[i]===0));
});
test('arrival disk is checked at selection, dispatch and during motion',()=>{
  const {grid,select}=fixture();
  grid.data[13*60+29]=115;
  assert.match(select(490,429).reason,/落点过近/);
  const {Simulator}=require('../sim/engine'),robot=new Simulator();
  const data=robot.frame(0);
  const n=20*60+29;
  data[n]=115;
  robot.command('导航:6.52:7.35',1);
  assert.match(robot.state.message,/落点过近/);
  assert.ok(!robot.task);
  data[n]=0;
  robot.command('导航:6.52:7.35',2);
  assert.ok(robot.task);
  data[n]=115;
  robot.step(52);
  assert.match(robot.state.message,/导航受阻/);
  assert.ok(!robot.task);
});
test('moving-frame selection uses capture pose, not current pose',()=>{
  const {p,f,grid}=fixture();
  f.navId=p.navId=1;
  p.x+=.2;p.a=.3;
  const preview=t=>R.preview(f,7,[480/959,429/539,480/959,429/539],p,grid,t);
  assert.ok(Math.abs(preview(500).goal.x-6.5)<1e-6);
  assert.ok(preview(1600).reason);
  p.navId=2;
  assert.ok(preview(500).reason);
});
test('retarget while walking preserves task, rejects invalid updates and cannot restart after stop',()=>{
  const {Simulator}=require('../sim/engine'),r=new Simulator();
  r.frame(0);r.command('导航:6.5:6.8',0);r.step(50);
  const task=r.task,y=r.state.y;
  r.command('改目标:6.8:6.7:'+task.id,60);
  assert.equal(r.task,task);
  assert.equal(task.nav.x,6.8);
  r.step(100);
  assert.ok(r.state.y<y);
  r.command('改目标:99:99:'+task.id,120);
  assert.equal(task.nav.x,6.8);
  r.command('停止',130);
  r.command('改目标:6.5:6.7:'+task.id,140);
  assert.equal(r.task,null);
});
test('moving obstacle appears in simulated lidar, moves, and clears',()=>{
  const {Simulator}=require('../sim/engine'),r=new Simulator();
  r.toggleTarget(0);
  const x=r.state.target.x;
  const grid=r.frame(0);
  assert.equal(grid[8*60+30],254);
  r.frame(100);
  assert.ok(r.state.target.x>x);
  r.toggleTarget(200);
  assert.equal(r.frame(300)[8*60+30],0);
});
