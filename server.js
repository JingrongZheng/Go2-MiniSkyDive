const http=require('node:http');
const fs=require('node:fs');
const {WebSocketServer}=require('ws');
const {Simulator}=require('./sim/engine');
const types={'/':'text/html','/style.css':'text/css','/docs/assets/logo.png':'image/png'};
for(const file of ['core/navigation','core/region','core/console','core/control',
                   'core/rgbd','sim/engine','sim/sim-depth','sim/sim']){
  types['/'+file+'.js']='text/javascript';
}
const server=http.createServer((req,res)=>{
  if(req.url==='/?bridge')req.url='/';
  if(!Object.hasOwn(types,req.url)){res.writeHead(404).end();return}
  res.setHeader('Content-Type',types[req.url]+'; charset=utf-8');
  fs.createReadStream(__dirname+(req.url==='/'?'/index.html':req.url)).pipe(res);
});
const sockets=new WebSocketServer({server,path:'/sim',maxPayload:256});
sockets.on('connection',ws=>{
  // Each connection owns a new simulated robot. Never forward to hardware.
  const robot=new Simulator();
  robot.command('锁定');
  let last=performance.now(),tick=0;
  function shutdown(){
    robot.command('锁定');
    clearInterval(timer);
    ws.terminate();
  }
  function send(){
    const now=performance.now();
    if(now-last>600 || ws.bufferedAmount>65536)return shutdown();
    robot.step(now);
    ws.send(JSON.stringify(robot.state));
    if(tick++%2===0)ws.send(robot.frame(now));
  }
  const timer=setInterval(send,50);
  ws.on('message',data=>{
    const name=data.toString(),now=performance.now();
    if(now-last>600)return shutdown();
    if(name==='ping'){last=now;ws.send('pong')}
    else if(name==='切换移动物体')robot.toggleTarget(now);
    else robot.command(name,now);
  });
  ws.on('error',shutdown);
  ws.on('close',shutdown);
});
if(require.main===module)server.listen(4173,process.env.HOST||'127.0.0.1');
module.exports=server;
