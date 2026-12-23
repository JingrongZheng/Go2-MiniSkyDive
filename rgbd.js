// Simulator RGB-D. Image coordinates are native pixels, depth is optical Z in metres.
const RGBD=(()=>{
  const reject=typeof module!=='undefined'?require('./engine').goalRejection:goalRejection;
  const K={w:960,h:540,cx:480,cy:270,f:530};
  function planes(height){
    const z=new Float32Array(K.w*K.h);
    for(let v=0;v<K.h;v++){
      const d=(v<K.cy?3-height:height)*K.f/Math.abs(v-K.cy);
      if(d<=16)z.fill(d,v*K.w,(v+1)*K.w);
    }
    return z;
  }
  function surface(z,u,top,bottom,d){
    for(let v=Math.max(0,Math.ceil(top));v<=Math.min(K.h-1,Math.floor(bottom));v++)
      z[v*K.w+u]=d;
  }
  // Match object-fit:cover and object-position:50% 100%.
  function pixel(x,y,w,h){
    const s=Math.max(w/K.w,h/K.h);
    return [(x+(K.w*s-w)/2)/s,(y+K.h*s-h)/s].map((v,i)=>Math.max(0,Math.min(i?K.h-1:K.w-1,Math.round(v))));
  }
  function connected({data,left,top},p){
    const start=(Math.floor(p.y*10+1e-9)-top)*60+Math.floor(p.x*10+1e-9)-left;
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
    if(frame.navId!=null){
      if(frame.navId!==p.navId||frame.pose!==p.pose||now-frame.time>1500)return fail('导航帧已失效');
    }else if(['x','y','a','pose'].some(k=>frame[k]!==p[k]))return fail('位姿已改变');
    if(!Array.isArray(box)||box.length!==4||!box.every(n=>Number.isFinite(n)&&n>=0&&n<=1))return fail('选区无效');
    const [l,t,r,b]=box.map((n,i)=>Math.round(n*((i%2?K.h:K.w)-1)));
    if(r<l||b<t)return fail('选区无效');
    const seen=connected(grid,p),region=new Set();
    const ca=Math.cos(frame.a),sa=Math.sin(frame.a);
    let goal=null,best=Infinity,ground=false,blocked='';
    for(let v=Math.max(t,K.cy+1);v<=b;v++)for(let u=l;u<=r;u++){
      const d=frame.depth[v*K.w+u];
      if(!(d>0&&Number.isFinite(d))||Math.abs(frame.height-(v-K.cy)*d/K.f)>.002)continue;
      ground=true;
      const right=(u-K.cx)*d/K.f;
      const x=frame.x+d*sa+right*ca,y=frame.y-d*ca+right*sa;
      const i=Math.floor(x*10+1e-9)-grid.left,j=Math.floor(y*10+1e-9)-grid.top;
      if(i<0||i>=60||j<0||j>=60)continue;
      const n=j*60+i;
      const reason=reject(grid,x,y);
      if(reason){blocked=reason;continue}
      if(!seen[n])continue;
      region.add(n);
      const score=(2*u-l-r)**2+(2*v-t-b)**2;
      if(score<best){best=score;goal={x,y,u,v,forward:d,left:-right}}
    }
    return {goal,region:[...region],reason:goal?'':blocked||(ground?'区域超出地图或无可达点':'请选有有效深度的地面')};
  }
  return {planes,surface,pixel,preview,K};
})();
if(typeof module!=='undefined')module.exports=RGBD;
