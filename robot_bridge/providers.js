// The NX BEV uses odom (+X forward at yaw 0, +Y left). The console uses
// a raster (+x right, +y down, heading clockwise from up). Reflect Y once.
const Go2Providers=(()=>{
  // Effective calibration for the measured stance. No IMU roll/pitch correction.
  const DEFAULT_CAM_OFFSET_M=Object.freeze([0.30,0,0.098]);
  const DEFAULT_CAM_ELEVATION_DEG=-10.4;
  function cameraTransform({height}){
    if(!Number.isFinite(height)||height<=0)throw new Error('Missing ground-relative height');
    const e=DEFAULT_CAM_ELEVATION_DEG*Math.PI/180,c=Math.cos(e),s=Math.sin(e);
    const [x,y,z]=DEFAULT_CAM_OFFSET_M;
    return [0,s,c,x, -1,0,0,y, 0,-c,s,height+z];
  }
  function cameraCone(k,odom){
    const m=cameraTransform(odom);
    const origin=[m[3],m[7]];
    const edge=u=>{
      const right=(u-k.cx)/k.fx;
      return [origin[0]+6*(m[2]+right*m[0]),origin[1]+6*(m[6]+right*m[4])];
    };
    return [edge(0),origin,edge(k.width)];
  }
  function pose({x,y,yaw}){
    if(![x,y,yaw].every(Number.isFinite))throw new Error('Invalid odometry');
    return {x,y:-y,a:Math.PI/2-yaw};
  }
  function odomGoal({x,y}){
    if(![x,y].every(Number.isFinite))throw new Error('Invalid goal');
    return {x,y:-y};
  }
  class BevProvider {
    update(d,time){
      const p=pose(d);
      if(!Number.isFinite(time)||!Number.isFinite(d.stamp)||!Number.isFinite(d.skew)||
         d.grid?.length!==3600||!d.grid.every(v=>[0,128,254,255].includes(v))||
         d.center?.length!==2||!d.center.every(v=>Number.isFinite(v)&&v>=30&&v<31))
        throw new Error('Invalid BEV');
      if(this.stamp===d.stamp)return false;
      const left=d.x*10-d.center[0],bottom=d.y*10-d.center[1];
      if([left,bottom].some(v=>Math.abs(v-Math.round(v))>1e-6))throw new Error('Invalid grid origin');
      const data=new Uint8Array(3600);
      for(let j=0;j<60;j++)data.set(d.grid.slice(j*60,j*60+60),(59-j)*60);
      this.frame={data,left:Math.round(left),top:-Math.round(bottom)-60,time};
      this.position=p;
      this.stamp=d.stamp;
      return true;
    }
    read(){return this.frame}
  }

  // Offline input contract. No camera intrinsics, alignment or extrinsics inferred.
  class AlignedFrameProvider {
    publish({id,time,rgb,depth,depthId,intrinsics,bodyFromCamera,groundTolerance,odom,pose:posture}){
      this.frame=null;
      if(bodyFromCamera===undefined)bodyFromCamera=cameraTransform(odom);
      if(id==null||id!==depthId||!Number.isFinite(time)||!posture||
         !intrinsics||![intrinsics.w,intrinsics.h].every(n=>Number.isInteger(n)&&n>0)||
         ![intrinsics.fx,intrinsics.fy].every(n=>Number.isFinite(n)&&n>0)||
         ![intrinsics.cx,intrinsics.cy].every(Number.isFinite)||
         rgb?.width!==intrinsics.w||rgb?.height!==intrinsics.h||
         !(depth instanceof Float32Array)||depth.length!==rgb.width*rgb.height||
         bodyFromCamera?.length!==12||!bodyFromCamera.every(Number.isFinite)||
         !Number.isFinite(groundTolerance)||groundTolerance<0)throw new Error('Invalid aligned RGB-D');
      this.frame={...pose(odom),pose:posture,id,time,rgb,depth:depth.slice(),
        intrinsics:{...intrinsics},bodyFromCamera:[...bodyFromCamera],groundTolerance};
    }
    read(){return this.frame&&{...this.frame}}
  }
  // Calibration keeps the measured location even inside an inflated or unknown cell.
  // Select a real sample near the median of the central patch, never a free neighbour.
  function measureBox(frame,start,end){
    const {intrinsics:k,depth,bodyFromCamera:m}=frame;
    const u=(start[0]+end[0])/2,v=(start[1]+end[1])/2;
    const radius=i=>Math.min(30,Math.max(2,Math.round(Math.abs(end[i]-start[i])/4)));
    const rx=radius(0),ry=radius(1),samples=[];
    for(let j=Math.max(0,Math.ceil(v-ry));j<=Math.min(k.h-1,v+ry);j++)
      for(let i=Math.max(0,Math.ceil(u-rx));i<=Math.min(k.w-1,u+rx);i++){
        const z=depth[j*k.w+i];
        if(Number.isFinite(z)&&z>0)samples.push({i,j,z});
      }
    if(samples.length<5)return null;
    samples.sort((a,b)=>a.z-b.z);
    const median=samples[Math.floor(samples.length/2)].z;
    const score=p=>((p.i-u)/rx)**2+((p.j-v)/ry)**2+((p.z-median)/.05)**2;
    const hit=samples.reduce((a,b)=>score(a)<=score(b)?a:b);
    const x=(hit.i-k.cx)*hit.z/k.fx,y=(hit.j-k.cy)*hit.z/k.fy;
    const axis=n=>m[n]*x+m[n+1]*y+m[n+2]*hit.z+m[n+3];
    const forward=axis(0),left=axis(4),height=axis(8);
    return {u:hit.i,v:hit.j,forward,left,height,
      x:frame.x+forward*Math.sin(frame.a)-left*Math.cos(frame.a),
      y:frame.y-forward*Math.cos(frame.a)-left*Math.sin(frame.a)};
  }
  // Search only inside the drawn region. Each patch must have a supported depth.
  function groundBox(frame,start,end){
    const mid=measureBox(frame,start,end)
    if(mid&&Math.abs(mid.height)<=.05)return mid
    const span=end.map((x,i)=>x-start[i])
    const candidates=[]
    for(const a of [.15,.325,.5,.675,.85])for(const b of [.15,.325,.5,.675,.85]){
      const center=[start[0]+span[0]*a,start[1]+span[1]*b]
      const delta=span.map(v=>Math.min(12,Math.abs(v)*.14))
      if(delta.some(v=>v<2))continue
      const pt=measureBox(frame,center.map((v,i)=>v-delta[i]),center.map((v,i)=>v+delta[i]))
      if(pt&&Math.abs(pt.height)<=.05)candidates.push({pt,score:(a-.5)**2+(b-.5)**2})
    }
    return candidates.sort((a,b)=>a.score-b.score)[0]?.pt||null
  }
  function resolveDrag(frozen,latest,start,end,now,moving){
    const first=groundBox(frozen,start,end)
    if(!first){
      const m=measureBox(frozen,start,end)
      return {error:m?'框内未找到地面 · 中心离地 '+(100*m.height).toFixed(1)+' cm（允许 ±5 cm）':'框内有效深度不足'}
    }
    if(moving||!latest||latest===frozen){
      if(now-frozen.time>1300)return {error:'选区过期 · 请重新拖框'}
      return {hit:first,frame:frozen}
    }
    // A stationary user may draw slowly. Never silently move the requested endpoint.
    if(now-frozen.time>10000||now-latest.time>1200)return {error:'画面过期 · 请重新拖框'}
    const next=groundBox(latest,start,end)
    const da=latest.a-frozen.a
    if(!next||Math.hypot(latest.x-frozen.x,latest.y-frozen.y)>.025||
       Math.abs(Math.atan2(Math.sin(da),Math.cos(da)))>.025||
       Math.hypot(next.x-first.x,next.y-first.y)>.05)
      return {error:'选区深度或机身位置已变化 · 请重新拖框'}
    return {hit:next,frame:latest}
  }
  // The map is a centered 600x600 canvas with a 6 m span, heading up.
  function mapPoint(d,u,v){
    const forward=(300-v)/100,left=(300-u)/100
    const c=Math.cos(d.yaw),s=Math.sin(d.yaw)
    const dx=c*forward-s*left,dy=s*forward+c*left
    const i=Math.floor(d.center[0]+10*dx),j=Math.floor(d.center[1]+10*dy)
    const cost=i>=0&&j>=0&&i<60&&j<60?d.grid[j*60+i]:255
    return {x:d.x+dx,y:d.y+dy,forward,left,cost}
  }
  function robotState(g){
    return {locked:!g?.owned||!g.live||g.profile!=='go2-v4'||!!g.fault,
      taken:g?.takeover!==false,isStanding:g?.standing===true,
      isStationary:g?.resting===false&&!g.action,action:g?.action};
  }
  return {mapPoint,resolveDrag,groundBox,measureBox,DEFAULT_CAM_OFFSET_M,DEFAULT_CAM_ELEVATION_DEG,cameraTransform,cameraCone,BevProvider,AlignedFrameProvider,pose,odomGoal,robotState};
})();
if(typeof module!=='undefined')module.exports=Go2Providers;
