// Only a validated drag may dispatch. Programmatic selection is preview-only.
function bindRegion({camera,current,grid,ready,submit,odometry,fit='cover'}){
  const $=s=>document.querySelector(s);
  const {abs,min,PI}=Math;
  const layer=$('#selection'), ink=layer.getContext('2d'),measure=$('#measure');
  const hint='单击测距 · 框选松开即导航';
  let snapshot=null,preview=null,drag=null;
  function navigateXY(x,y){
    if(!ready())return;
    const reason=Go2Navigation.goalRejection(grid(),x,y);
    if(reason){
      $('#navStatus').textContent=reason;
      return;
    }
    const {navId}=current();
    resetRegion();
    submit({x,y,navId});
  }
  function marker(c,u,v,r){
    c.save();c.beginPath();c.arc(u,v,r,0,2*PI);
    c.strokeStyle='#071e26';c.lineWidth=r*.65;c.stroke();
    c.strokeStyle='#77efff';c.lineWidth=r*.32;c.stroke();
    c.fillStyle='white';c.beginPath();c.arc(u,v,r*.29,0,2*PI);c.fill();c.restore();
  }
  function resetRegion(reason=hint){
    if(snapshot&&current().navId==null){
      $('#navStatus').textContent='单击导航';
      $('#result').textContent='预览已清除';
    }
    snapshot=preview=drag=null;
    ink.clearRect(0,0,layer.width,layer.height);
    measure.textContent=reason;
    odometry();
  }
  function freeze(){
    resetRegion();
    if(!ready()){measure.textContent='请检查控制权、位姿和地图';return null}
    snapshot=camera.read();
    if(!snapshot){measure.textContent='等待对齐深度';return null}
    layer.width=snapshot.intrinsics.w;
    layer.height=snapshot.intrinsics.h;
    snapshot={...snapshot,navId:current().navId};
    return snapshot;
  }
  function capture(){return structuredClone(freeze())}
  function boxInk([l,t,r,b]){
    ink.clearRect(0,0,layer.width,layer.height);
    if(drag&&snapshot)ink.putImageData(snapshot.rgb,0,0);
    ink.save();ink.fillStyle='#ff26331a';ink.strokeStyle='#ff2633';ink.lineWidth=2;
    ink.fillRect(l,t,r-l,b-t);ink.strokeRect(l,t,r-l,b-t);ink.restore();
  }
  function selectRegion(id,box){
    if(!ready()||!snapshot||snapshot.id!==id)return {reason:'帧失效或地图不可用'};
    const result=RGBD.preview(snapshot,id,box,current(),grid(),performance.now());
    if(!result.region.length&&result.reason==='选区无效'){resetRegion(result.reason);return result}
    if(current().navId!=null){
      ink.clearRect(0,0,layer.width,layer.height);
      measure.textContent=result.goal?'导航中 · 拖框可更新目标':result.reason+' · 继续原导航';
      snapshot=null;
      return result;
    }
    preview=result;
    $('#navStatus').textContent=result.goal?'测距预览 · 拖框导航':result.reason;
    $('#result').textContent=result.goal?'已选目标 · 尚未出发':result.reason;
    boxInk(box.map((n,i)=>n*(i%2?layer.height-1:layer.width-1)));
    const g=result.goal;
    if(g)marker(ink,g.u,g.v,9);
    measure.textContent=g?'预览 · 前 '+g.forward.toFixed(2)+' m · '+(g.left>=0?'左 ':'右 ')+abs(g.left).toFixed(2)+' m · Esc 清除':result.reason;
    odometry();
    return structuredClone(result);
  }
  // Ordered normalized corners [left, top, right, bottom]. Never issue motion here.

  function pointerPixel(e){
    const r=layer.getBoundingClientRect();
    return RGBD.pixel(e.clientX-r.left,e.clientY-r.top,r.width,r.height,snapshot.intrinsics,fit);
  }
  function bounds(e){
    const [u,v]=pointerPixel(e),[l,t]=drag.start;
    return [min(l,u),min(t,v),Math.max(l,u),Math.max(t,v)];
  }
  layer.onpointerdown=e=>{
    if(!e.isPrimary||e.button!==0||drag||!freeze())return;
    const start=pointerPixel(e);
    if(!start)return resetRegion();
    drag={start,pointer:e.pointerId,x:e.clientX,y:e.clientY};
    layer.setPointerCapture(e.pointerId);
    ink.putImageData(snapshot.rgb,0,0);
    measure.textContent=current().navId!=null?'冻结选区 · 松开更新目标 · Space 停止':'松开框选即导航 · Esc 取消';
  };
  layer.onpointermove=e=>{if(drag?.pointer===e.pointerId&&pointerPixel(e))boxInk(bounds(e))};
  layer.onpointerup=e=>{
    if(drag?.pointer!==e.pointerId)return;
    const r=layer.getBoundingClientRect();
    if(!pointerPixel(e)||e.clientX<r.left||e.clientX>=r.right||e.clientY<r.top||e.clientY>=r.bottom){
      resetRegion('已取消框选');return;
    }
    const boxSelected=abs(e.clientX-drag.x)>=5&&abs(e.clientY-drag.y)>=5;
    const box=bounds(e).map((n,i)=>n/(i%2?layer.height-1:layer.width-1));
    drag=null;
    if(!ready()){resetRegion('地图不可用');return}
    const {goal}=selectRegion(snapshot.id,box);
    if(boxSelected&&goal)navigateXY(goal.x,goal.y);
  };
  layer.onpointercancel=()=>resetRegion();
  window.addEventListener('blur',()=>{if(drag)resetRegion()});
  document.addEventListener('keydown',e=>{if(e.key==='Escape')resetRegion()});
  setInterval(()=>{
    if(snapshot&&(!ready()||performance.now()-snapshot.time>(snapshot.navId!=null?1500:15000)))resetRegion('预览已过期 · 请重新选择');
  },100);


  return {capture,selectRegion,navigateXY,resetRegion,marker,hint,measure,
    get snapshot(){return snapshot},get preview(){return preview},get drag(){return drag}};
}
