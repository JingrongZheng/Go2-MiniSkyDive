const test=require('node:test');
const assert=require('node:assert/strict');
const {Simulator,Costmap}=require('../sim/engine');

test('single beam clears to hit, inflates known space and leaves shadow unknown',()=>{
  const grid=new Costmap().update(0,0,1,[[Math.PI/2,1.01,true]]);
  const row=grid.slice(30*60,31*60);
  assert.equal(grid.length,3600);
  assert.equal(row[31],0);
  assert.equal(row[40],254);
  assert.ok(row[39]>0&&row[39]<254);
  assert.equal(row[41],255);
});
test('rolling shifts world cells, expires and evicts old observations',()=>{
  const g=new Costmap();
  g.update(0,0,1,[[Math.PI/2,1.01,true]]);
  assert.equal(g.update(.2,0,100,[])[1838],254);
  assert.equal(g.update(.2,0,3100,[])[1838],255);
  g.update(0,0,4000,[[Math.PI/2,1.01,true]]);
  g.update(8,0,4100,[]);
  assert.equal(g.update(0,0,4200,[])[1840],255);
});
test('new free ray removes old obstacle',()=>{
  const g=new Costmap();
  g.update(0,0,1,[[Math.PI/2,1.01,true]]);
  assert.equal(g.update(0,0,2,[[Math.PI/2,2,false]])[1840],0);
});
test('takeover interrupts motion and requires explicit unlock',()=>{
  const r=new Simulator();
  r.command('前进 30cm',0);
  r.step(500);
  const y=r.state.y;
  assert.ok(y<8.3);
  for(const name of ['接管','解锁','释放','前进 30cm'])r.command(name,600);
  r.step(3000);
  assert.equal(r.state.y,y);
  assert.ok(r.state.locked);
});

test('network simulator sends binary frames and drops clients without heartbeat',{timeout:4000},async t=>{
  const server=require('../server');
  const {once}=require('node:events');
  const WebSocket=require('ws');
  server.listen(0,'127.0.0.1');
  await once(server,'listening');
  const ws=new WebSocket('ws://127.0.0.1:'+server.address().port+'/sim');
  t.after(()=>{ws.terminate();server.close()});
  const frames=[],states=[];
  ws.on('message',(data,binary)=>{
    if(binary)frames.push(data.length);
    else states.push(JSON.parse(data));
  });
  await once(ws,'open');
  await once(ws,'message');
  ws.send('解锁');
  ws.send('右转 90°');
  await once(ws,'close');
  assert.ok(states[0].locked);
  assert.ok(states.some(s=>s.a>0));
  assert.ok(frames.length && frames.every(size=>size===3600));
});

test('stop inhibits commands without truncating a firmware performance',()=>{
  const r=new Simulator();
  r.command('打招呼',0);
  r.command('停止',100);
  r.command('解锁',200);
  r.step(500);
  assert.equal(r.state.action,'打招呼');
  assert.ok(r.state.locked);
  r.step(3000);
  assert.equal(r.state.action,'');
  assert.ok(r.state.locked);
});

test('tap, fixed duration and hold with missed renewal',()=>{
  const r=new Simulator();

  r.command('定时:W',300);
  r.step(2800);
  assert.ok(Math.abs(r.state.y-7.675)<1e-6);
  r.command('按住:W',3000);
  r.command('续按',3200);
  r.step(3400);
  assert.ok(r.task);
  r.step(3700);
  assert.ok(!r.task);
  assert.ok(Math.abs(r.state.y-7.55)<1e-6);
});

test('keyboard taps use the same distance and angle at both speeds',()=>{
  for(const speed of ['常速','快速']){
    for(const [key,dx,dy,deg] of [['W',0,-.3,0],['S',0,.3,0],['A',0,0,-15],['D',0,0,15],['Q',-.2,0,0],['E',.2,0,0]]){
      const r=new Simulator();
      r.command(speed,0);
      r.command('点按:'+key,0);
      r.step(2000);
      const {x,y,a}=r.state;
      assert.ok(Math.hypot(x-6.5-dx,y-8.3-dy,a-deg*Math.PI/180)<1e-6);
    }
  }
});

test('navigation rejects unknown, inflated, occupied and stale goals',()=>{
  const r=new Simulator();
  const grid=r.frame(0);
  for(const cost of [255,115,254]){
    const n=grid.indexOf(cost);
    assert.ok(n>=0);
    const u=(r.latest.left+n%60+.5)/10,v=(r.latest.top+Math.floor(n/60)+.5)/10;
    r.command('导航:'+u+':'+v,10);
    assert.ok(!r.task);
    assert.match(r.state.message,/拒绝导航/);
  }
  r.command('导航:6.5:7.3',500);
  assert.equal(r.state.message,'地图过期');
});

test('navigation arrives, cancels and never resumes on takeover release',()=>{
  const r=new Simulator();
  r.frame(0);
  r.command('导航:6.5:8',0);
  for(let t=50;t<=1100;t+=50){r.frame(t);r.step(t)}
  assert.equal(r.state.message,'已到达');
  for(const cmd of ['停止','取消导航','接管']){
    r.command('导航:6.5:7.3',1150);
    assert.ok(r.task.nav);
    r.command('点按:W',1160);
    assert.ok(r.task.nav);
    r.command(cmd,1170);
    assert.ok(!r.task);
  }
  r.command('释放',1200);
  assert.ok(r.state.locked&&!r.task);
});
test('drive gear changes linear and angular velocity but not navigation',()=>{
  for(const [gear,v,w] of [['常速',.25,.3],['快速',.4,.6]]){
    const r=new Simulator();
    r.command(gear,0);
    r.command('按住:W',0);
    assert.equal(r.task.vy,-v);
    r.command('停止',5);
    r.command('定时:A',10);
    assert.equal(r.task.omega,-w);
    assert.equal(r.task.until,2510);
    r.command('停止',15);
    r.frame(20);
    r.command('导航:6.5:7.3',20);
    r.step(120);
    assert.ok(Math.abs(r.state.y-8.27)<1e-6);
  }
});
