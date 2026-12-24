const test=require('node:test');
const assert=require('node:assert/strict');
const {Simulator}=require('../sim/engine');

test('navigation cannot overlap drive or action; cancellation alone cannot prove standstill',()=>{
  const r=new Simulator();
  r.frame(0);
  r.command('导航:6.5:7.3',10);
  const task=r.task;
  assert.ok(task.nav);
  for(const name of ['打招呼','坐下','按住:W','定时:A','点按:Q']){
    r.command(name,20);
    assert.equal(r.task,task);
  }
  r.command('取消导航',30);
  const provider=r.providers.robotState;
  const read=provider.read.bind(provider);
  provider.read=()=>({...read(),isStationary:false});
  for(const name of ['坐下','按住:W','导航:6.5:7.3']){
    r.command(name,40);
    assert.equal(r.task,null);
  }
  provider.read=read;
  r.command('坐下',50);
  assert.equal(r.control.active,r.control.executors.action);
  r.step(900);
  assert.equal(provider.read().isStanding,false);
  r.command('点按:W',910);
  assert.equal(r.task,null);
  r.command('站立',920);
  r.step(1800);
  r.command('打招呼',1810);
  assert.equal(r.control.active,r.control.executors.action);
  r.command('接管',1850);
  assert.equal(r.task.inhibited,true);
});

test('pose feedback is a snapshot and the map follows the provider',()=>{
  const r=new Simulator(),p=r.providers.pose.read();
  p.x=99;
  r.frame(10);
  assert.equal(r.latest.left,35);
  assert.equal(r.providers.costmap.read().time,10);
  r.command('按住:W',20);
  assert.equal(r.control.active,r.control.executors.drive);
  r.step(150);
  assert.ok(r.providers.pose.read().y<p.y);
  r.command('松开',160);
  assert.equal(r.control.active,null);
});
