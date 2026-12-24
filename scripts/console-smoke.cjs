// Optional Windows smoke test. No requests are forwarded to robot services.
const {chromium}=require('playwright-core');
const {execFileSync}=require('node:child_process');
const {readFileSync}=require('node:fs');
const assert=require('node:assert/strict');
const server=require('../server');
async function main(){
  const html=execFileSync('python',['-B','-c','from robot_bridge.console import hardware_page; import sys; sys.stdout.buffer.write(hardware_page())']);
  const browser=await chromium.launch({channel:'msedge',headless:true});
  try{
    await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));
    const url='http://127.0.0.1:'+server.address().port+'/';
    const errors=[];
    for(const mode of ['','?bridge','hardware']){
      const page=await browser.newPage({viewport:{width:1440,height:900}});
      page.on('pageerror',e=>errors.push(e.message));
      page.setDefaultTimeout(4500);
      if(mode==='hardware'){
        const sent=[];
        let peer,live=false,stamp=0;
        const goals=[];
        const gate={profile:'go2-v4',owned:false,busy:false,live:true,standing:true,
          clear:['forward','sit'],seq:'fixture',takeover:false,resting:false,timed_ms:2500};
        await page.routeWebSocket(/.*/,ws=>{
          peer=ws;
          ws.onMessage(m=>{const packet=JSON.parse(m);sent.push(packet.cmd);if(packet.cmd==='nav')goals.push(packet)});
        });
        const jpeg=Buffer.from(await page.evaluate(()=>{
          const c=document.createElement('canvas');
          c.width=640;c.height=480;
          return c.toDataURL('image/jpeg').split(',')[1];
        }),'base64');
        const meta=Buffer.from(JSON.stringify({depth:'float32-le-m',jpeg_bytes:jpeg.length,
          intrinsics:{cx:320,cy:240,fx:600,fy:600,width:640,height:480}}));
        const pair=Buffer.concat([Buffer.alloc(4),meta,jpeg,Buffer.from(new Float32Array(640*480).fill(.92).buffer)]);
        pair.writeUInt32LE(meta.length);
        await page.route('**/*',route=>{
          const path=new URL(route.request().url()).pathname;
          if(path==='/')return route.fulfill({body:html,contentType:'text/html; charset=utf-8'});
          if(['/hardware.js','/providers.js'].includes(path))return route.fulfill({body:readFileSync('robot_bridge'+path),contentType:'text/javascript; charset=utf-8'});
          if(live&&path==='/rgbd')return route.fulfill({body:pair,headers:{'X-Frame':String(++stamp)}});
          if(live&&path==='/frame.jpg')return route.fulfill({body:jpeg,contentType:'image/jpeg',headers:{'X-Frame':String(++stamp)}});
          if(live&&path==='/status')return route.fulfill({json:{source:'D435',takeover:false}});
          if(live&&path==='/data')return route.fulfill({json:{grid:Array(3600).fill(0),center:[30,30],x:0,y:0,height:.306,yaw:0,skew:0,stamp:++stamp}});
          if(['/frame.jpg','/status','/data'].includes(path))return route.fulfill({status:503});
          if(route.request().url().startsWith(url))return route.continue();
          return route.abort();
        });
        await page.goto(url);
        await page.waitForTimeout(400);
        await page.keyboard.press('w');
        assert.equal(await page.locator('#selection').isVisible(),false);
        assert.equal(await page.locator('#lock').isDisabled(),true);
        assert.match(await page.innerText('#link'),/真机/);
        assert.match(await page.innerText('#measure'),/不可用/);
        assert.ok(sent.length&&sent.every(cmd=>cmd==='ping'));
        live=true;
        const heartbeat=setInterval(()=>peer.send(JSON.stringify(gate)),60);
        try{
          await page.waitForFunction(()=>!document.querySelector('#lock').disabled);
          await page.keyboard.press('w');
          assert.ok(sent.every(cmd=>cmd==='ping'));
          await page.locator('#lock').click();
          await page.waitForTimeout(100);
          assert.ok(sent.includes('arm'));
          gate.owned=gate.busy=true;
          await page.waitForFunction(()=>!document.querySelector('#sit').disabled);
          await page.keyboard.press('w');
          await page.keyboard.press('Shift+w');
          await page.keyboard.down('w');
          await page.keyboard.down('w'); // browser auto-repeat
          await page.waitForTimeout(260);
          await page.keyboard.up('w');
          await page.waitForTimeout(100);
          assert.deepEqual(sent.filter(cmd=>cmd!=='ping'),['arm','forward','timed:forward','forward']);
          const inject=async(code,key)=>page.evaluate(([code,key])=>{
            for(const type of ['keydown','keyup'])
              window.dispatchEvent(new KeyboardEvent(type,{key,code}));
          },[code,key]);
          const count=()=>sent.filter(c=>c==='forward').length;
          const before=count();
          await inject('','w');
          await inject('Unidentified','W');
          await inject('KeyX','w');
          await page.waitForTimeout(120);
          assert.equal(count(),before+2);
          gate.nav_enabled=gate.sticky=gate.map_nav=true;
          gate.reason='停止并锁定';
          gate.owned=gate.busy=false;
          await page.waitForFunction(()=>document.querySelector('#result').textContent.includes('请点击右上角「启用驾驶与导航」'),null,{timeout:3000});
          assert.doesNotMatch(await page.innerText('#gate'),/停止并锁定/);
          gate.reason='';
          await page.waitForFunction(()=>document.querySelector('#measure').textContent.includes('只读标定'));
          await page.locator('#selection').waitFor({state:'visible'});
          const box=await page.locator('#selection').boundingBox();
          const drag=async(dx=0)=>{
            await page.mouse.move(box.x+box.width*(.46+dx),box.y+box.height*.73);
            await page.mouse.down();
            await page.mouse.move(box.x+box.width*(.54+dx),box.y+box.height*.83,{steps:14});
            await page.mouse.up();
            await page.waitForTimeout(120);
          };
          await drag();
          assert.ok(!sent.includes('nav'));
          gate.owned=gate.busy=true;
          await page.waitForFunction(()=>document.querySelector('#measure').textContent.includes('框选松开'));
          await drag();
          assert.equal(sent.filter(c=>c==='nav').length,1);
          gate.action='nav';gate.seq='second';
          await page.waitForTimeout(200);
          await drag(.06);
          assert.equal(sent.filter(c=>c==='nav').length,2);
          assert.notEqual(goals[0].left,goals[1].left);
          assert.equal(goals[1].seq,'second');
          assert.equal(sent.filter(c=>['hold','stop','halt','pause'].includes(c)).length,0);
          gate.seq='third';
          await page.waitForTimeout(200);
          const radar=await page.locator('#path').boundingBox();
          await page.mouse.click(radar.x+radar.width/2-radar.height*.16,radar.y+radar.height/2);
          await page.waitForTimeout(100);
          assert.equal(sent.filter(c=>c==='nav').length,3);
          gate.seq='fourth';
          await page.waitForTimeout(150);
          gate.action=null;gate.reason='已到达';
          await page.waitForTimeout(180);
          gate.action='nav';gate.reason='导航中';
          await page.waitForTimeout(180);
          await page.keyboard.press('Space');
          await page.waitForTimeout(100);
          assert.equal(sent.filter(c=>c!=='ping').at(-1),'halt');
          await page.evaluate(()=>window.dispatchEvent(new Event('blur')));
          await page.waitForTimeout(100);
          assert.equal(sent.filter(c=>c!=='ping').at(-1),'pause');
          assert.match(await page.innerText('#lock'),/退出驾驶/);
          gate.action=null;
          gate.takeover=true;
          await page.waitForTimeout(200);
          await page.keyboard.press('w');
          await page.waitForTimeout(100);
          assert.equal(count(),before+2);
        }catch(error){console.error(errors,await page.innerText('body'));throw error}finally{clearInterval(heartbeat)}
      }else{
        await page.goto(url+mode);
        if(mode)await page.locator('#lock').click();
        await page.waitForFunction(()=>window.simRGBD?.capture());
        const box=await page.locator('#selection').boundingBox();
        const drag=async x=>{
          await page.mouse.move(box.x+box.width*x,box.y+box.height*.71);
          await page.mouse.down();
          await page.mouse.move(box.x+box.width*(x+.05),box.y+box.height*.83);
          await page.mouse.up();
        };
        await drag(.47);
        await page.waitForFunction(()=>document.querySelector('#state').textContent==='执行中');
        await drag(.55);
        await page.waitForFunction(()=>document.querySelector('#result').textContent.includes('更新目标'));
        await page.keyboard.press('Space');
        await page.waitForFunction(()=>document.querySelector('#state').textContent==='静止');
        await page.keyboard.press('w');
        await page.waitForFunction(()=>document.querySelector('#state').textContent==='执行中');
        await page.locator('#stop').click();
        await page.waitForFunction(()=>document.querySelector('#state').textContent==='静止');
        await page.locator('#fast').click();
        await page.waitForFunction(()=>document.querySelector('#fast').getAttribute('aria-pressed')==='true');
        await page.locator('#坐下').click();
        await page.waitForFunction(()=>document.querySelector('#pose').textContent==='坐下');
      }
      for(const [width,height] of [[1440,900],[1280,720]]){
      await page.setViewportSize({width,height});
      const clipped=await page.locator('section').evaluateAll(els=>els.filter(el=>el.scrollHeight>el.clientHeight+2).map(el=>el.className));
      console.log(mode||'local',await page.innerText('#link'),{clipped,errors});
      assert.deepEqual(errors,[]);
      assert.deepEqual(clipped,[]);
      }
      await page.close();
    }
  }finally{await browser.close();server.close()}
}
main().catch(e=>{console.error(e);process.exitCode=1});
