// Synthetic optical Z buffer. Never loaded by the hardware console.
const SimDepth=(()=>{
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
  return {K,planes,surface};
})();
if(typeof module!=='undefined')module.exports=SimDepth;
