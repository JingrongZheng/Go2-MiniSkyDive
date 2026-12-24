// Aligned RGB-D. Image coordinates are native pixels, depth is optical Z in metres.
const RGBD=(()=>{
  const reject=typeof module!=='undefined'?require('./core/navigation').goalRejection:Go2Navigation.goalRejection;
  // Simulation uses bottom-aligned cover. Hardware uses centered contain.
  function pixel(x,y,w,h,k,fit="cover"){
    const s=fit==="contain"?Math.min(w/k.w,h/k.h):Math.max(w/k.w,h/k.h);
    const offset=(h-k.h*s)*(fit==="contain"?.5:1);
    if(fit==="contain"&&(x<(w-k.w*s)/2||x>=(w+k.w*s)/2||y<offset||y>=h-offset))return null;
    return [(x+(k.w*s-w)/2)/s,(y-offset)/s].map((v,i)=>Math.max(0,Math.min(i?k.h-1:k.w-1,Math.round(v))));
  }
  function connected({data,left,top},p){
    const x=Math.floor(p.x*10+1e-9)-left,y=Math.floor(p.y*10+1e-9)-top;
    if(x<0||y<0||x>=60||y>=60)return new Uint8Array(3600);
    const start=y*60+x;
    const seen=new Uint8Array(3600),queue=[];
    if(data[start]===0){queue.push(start);seen[start]=1}
    for(let i=0;i<queue.length;i++){
      const n=queue[i];
      for(const m of [n-60,n+60,n-1,n+1]){
        if(data[m]!==0||seen[m]||Math.abs(n%60-m%60)>1)continue;
        seen[m]=1;queue.push(m);
      }
    }
    return seen;
  }
  function preview(frame,id,box,p,grid,now){
    const fail=reason=>({reason,region:[]});
    if(!frame||id!==frame.id||now-frame.time>15000||now<frame.time)return fail('选区帧已过期');
    const k=frame.intrinsics;
    if(!k)return fail('缺少相机内参');
    const {w,h,cx,cy,fx=k.f,fy=k.f}=k;
    // Row-major optical (right,down,Z) to level body (forward,left,up), metres.
    const m=frame.bodyFromCamera??[0,0,1,0, -1,0,0,0, 0,-1,0,frame.height];
    const tolerance=frame.groundTolerance??.002;
    if(![w,h].every(Number.isInteger)||w<=0||h<=0||frame.depth?.length!==w*h||
       ![fx,fy,cx,cy,tolerance,frame.x,frame.y,frame.a,p.x,p.y,p.a,now,frame.time].every(Number.isFinite)||
       fx<=0||fy<=0||tolerance<0||m.length!==12||!m.every(Number.isFinite)||
       grid?.data?.length!==3600||![grid.left,grid.top].every(Number.isInteger))return fail('标定或观测无效');
    if(frame.navId!==p.navId)return fail('导航帧已失效');
    if(frame.navId!=null){
      if(frame.navId!==p.navId||frame.pose!==p.pose||now-frame.time>1500)return fail('导航帧已失效');
    }else if(['x','y','a','pose'].some(k=>frame[k]!==p[k]))return fail('位姿已改变');
    if(!Array.isArray(box)||box.length!==4||!box.every(n=>Number.isFinite(n)&&n>=0&&n<=1))return fail('选区无效');
    const [l,t,r,b]=box.map((n,i)=>Math.round(n*((i%2?h:w)-1)));
    if(r<l||b<t)return fail('选区无效');
    const seen=connected(grid,p),region=new Set();
    const ca=Math.cos(frame.a),sa=Math.sin(frame.a);
    let goal=null,best=Infinity,ground=false,blocked='';
    for(let v=t;v<=b;v++)for(let u=l;u<=r;u++){
      const d=frame.depth[v*w+u];
      if(!(d>0&&Number.isFinite(d)))continue;
      const rx=(u-cx)*d/fx,dy=(v-cy)*d/fy;
      if(Math.abs(m[8]*rx+m[9]*dy+m[10]*d+m[11])>tolerance)continue;
      const forward=m[0]*rx+m[1]*dy+m[2]*d+m[3];
      const right=-(m[4]*rx+m[5]*dy+m[6]*d+m[7]);
      if(forward<=0)continue;
      ground=true;
      const x=frame.x+forward*sa+right*ca,y=frame.y-forward*ca+right*sa;
      const i=Math.floor(x*10+1e-9)-grid.left,j=Math.floor(y*10+1e-9)-grid.top;
      if(i<0||i>=60||j<0||j>=60)continue;
      const n=j*60+i;
      const reason=reject(grid,x,y);
      if(reason){blocked=reason;continue}
      if(!seen[n])continue;
      region.add(n);
      const score=(2*u-l-r)**2+(2*v-t-b)**2;
      if(score<best){best=score;goal={x,y,u,v,forward,left:-right}}
    }
    return {goal,region:[...region],reason:goal?'':blocked||(ground?'区域超出地图或无可达点':'请选有有效深度的地面')};
  }
  return {pixel,preview};
})();
if(typeof module!=='undefined')module.exports=RGBD;
