"""Go2 drive, posture and local MPPI bridge. Only the NX worker may write to the sport interface."""
import asyncio
import math
import multiprocessing
import secrets
import threading
import time
from pathlib import Path

from aiohttp import web, ClientSession, ClientTimeout

clock = time.monotonic
TIMED_SECONDS = 2.5
HOLD_LEASE = .30
HOLD_LIMIT = 10
POSTURES = {"stand":1004, "sit":1009, "down":1005, "rise":1010}
SPEEDS = {"normal":(.25,.30), "fast":(.40,.60)}
STEPS = {"forward":(1,0,0,.30), "back":(-1,0,0,.30),
         "left":(0,1,0,.20), "right":(0,-1,0,.20),
         "ccw":(0,0,1,math.pi/12), "cw":(0,0,-1,math.pi/12),
         "ccw90":(0,0,1,math.pi/2), "cw90":(0,0,-1,math.pi/2)}


def brake_watch(pipe):
    """Independent stop-only publisher. An idle link never publishes."""
    import rclpy
    from unitree_api.msg import Request
    rclpy.init()
    node=rclpy.create_node('go2_brake_watch',enable_rosout=False,start_parameter_services=False)
    pub=node.create_publisher(Request,'/api/sport/request',1)
    active=False
    try:
        while True:
            if pipe.poll(.25):
                active=pipe.recv()
                if active:
                    if clock()-active>.22 or not pub.get_subscription_count():
                        break
                    pipe.send(active)
            elif active:
                break
    except (EOFError,OSError):
        pass
    finally:
        if active:
            for _ in range(4):
                if Path('/tmp/go2_rc_takeover').exists():
                    break
                msg=Request()
                msg.header.identity.api_id=1003
                pub.publish(msg)
                time.sleep(.04)
        node.destroy_node()
        rclpy.shutdown()


def check_points(action):
    """Robot-frame FLU sample points (m) for center-point path & directional turns."""
    vx, vy, w, _ = STEPS[action]
    if vx:
        return [(vx*d, 0.0) for d in (0.45, 0.50, 0.55, 0.60, 0.65, 0.70, 0.75)]
    if vy > 0:
        return [(0.0, d) for d in (0.28, 0.33, 0.38, 0.43, 0.48)]
    if vy < 0:
        return [(0.0, -d) for d in (0.28, 0.33, 0.38, 0.43, 0.48)]
    # Turning sweeps front into +w side and tail into -w side; A (w>0) and D (w<0) are disjoint.
    pts = []
    for deg in (15, 25, 35, 45, 55):
        ang = math.radians(w * deg)
        px, py = 0.50 * math.cos(ang), 0.50 * math.sin(ang)
        pts.append((px, py))
        pts.append((-px, -py))
    return pts


def check_grid(data, action):
    grid = data["grid"]
    if len(grid) != 3600:
        return False
    cx, cy = data["center"]
    c, s = math.cos(data["yaw"]), math.sin(data["yaw"])
    seen = set()
    for rx, ry in check_points(action):
        col = math.floor(cx + (c * rx - s * ry) * 10)
        row = math.floor(cy + (s * rx + c * ry) * 10)
        if not (0 <= col < 60 and 0 <= row < 60):
            return False
        seen.add((col, row))
    return bool(seen) and all(grid[row * 60 + col] == 0 for col, row in seen)


class Gate:
    def __init__(self):
        self.owner = None
        self.action = None
        self.reason = '已锁定'
        self.gear = "normal"
        self.deadline = self.lease = 0
        self.paused = False
        self.rest_until = 0
        self.kind = 'tap'
        self.seq = secrets.token_hex(12)

    def lock(self, reason):
        self.owner = self.action = None
        self.paused=False
        self.reason = reason
        self.seq = secrets.token_hex(12)

    def finish(self,now,reason="本步结束"):
        self.action=None
        self.seq=secrets.token_hex(12)
        self.rest_until=now+.5
        self.deadline=0
        self.reason=reason

    def pause(self,now,reason='等待数据恢复'):
        # Invalidate the current command without transferring control.
        if self.action:
            self.finish(now,reason)
        if not self.paused:
            self.paused=True
            self.seq=secrets.token_hex(12)
            self.reason=reason

    def tick(self, now, fault):
        if not self.owner: return
        if fault in ('遥控接管','takeover','控制权检查失败','停止监控离线','运动监控离线'):
            self.lock(fault)
        elif fault or now>=self.lease:
            self.pause(now,fault or ('运动心跳中断，已停车' if self.action else '等待连接恢复'))
        elif self.action and self.kind=='hold' and now>=self.hold_until:
            self.finish(now,'长按中断，已停车 · 松开后可重新按键')
        elif self.action and now>=self.deadline:
            self.finish(now,'导航超时' if self.action=='nav' else '本步结束')

    def command(self, client, seq, cmd, now, fault, pose):
        self.tick(now,fault)
        kind,sep,direction=cmd.partition(':')
        if sep:
            if kind not in ('timed','hold') or direction not in STEPS:
                return
            if kind=='hold' and direction.endswith('90'):
                return
            cmd=direction
        else:
            kind='tap'
        if cmd == 'stop':
            self.lock('停止并锁定')
        elif cmd=='halt' and self.owner==client:
            self.finish(now,'已停止')
        elif fault or seq != self.seq:
            return
        elif cmd == 'arm' and not self.owner:
            self.owner = client
            self.lease,self.deadline = now+.35,0
            self.paused=False
            self.reason = '已启用'
            self.seq = secrets.token_hex(12)
        elif self.owner == client:
            if cmd == 'ping':
                self.lease = now+.35
                self.paused=False
            elif self.paused:
                return
            elif cmd=='renew' and self.action and self.kind=='hold':
                self.hold_until=now+HOLD_LEASE
            elif cmd=='release' and self.action and self.kind=='hold':
                self.finish(now)
            elif cmd in STEPS and not self.action and now>=self.rest_until:
                self.kind=kind
                self.action = cmd
                self.start = pose
                self.deadline = now+STEPS[cmd][3]/max(map(abs,self.velocity(cmd)))
                if kind=='timed':
                    self.deadline=now+TIMED_SECONDS
                self.reason = '定时运动 · 2.5 秒' if kind=='timed' else '执行单步'
                if kind=='hold':
                    self.deadline=now+HOLD_LIMIT
                    self.hold_until=now+HOLD_LEASE
                    self.reason='长按行驶 · 松开停止'
                # The press token remains valid until release/timeout. The browser
                # can renew immediately without waiting for the first round trip.
                if kind!='hold':
                    self.seq = secrets.token_hex(12)

    def velocity(self,action):
        linear,angular=SPEEDS[self.gear]
        x,y,w,_=STEPS[action]
        return x*linear,y*linear,w*angular

    def progress(self, pose):
        x,y,a = self.start
        turn = pose[2]-a
        dist = math.hypot(pose[0]-x,pose[1]-y)
        angle = abs(math.atan2(math.sin(turn),math.cos(turn)))
        _,_,w,target = STEPS[self.action]
        if self.kind=='tap' and (angle if w else dist) >= target:
            self.finish(clock())
        elif (w and dist>.07) or (not w and angle>.14):
            self.finish(clock(),'位姿偏移，已停车')


class Bridge:
    def __init__(self, live, navigator=None):
        self.nav=navigator
        self.live = live
        self.gate = Gate()
        self.guard = threading.RLock()
        self.state = self.grid = self.services = self.worker = -100
        self.standing = False
        self.low_stamp=-100
        self.contacts=0
        self.uncertain=False
        self.pose = None
        self.clear = []
        self.mode = None
        self.sent = False
        self.idle = False
        self.brake = None
        self.camera = -100
        self.settle = 0
        self.level = False
        self.pending = None

    def fault(self, now):
        if now-self.worker>.25: return '运动监控离线'
        if Path('/tmp/go2_rc_takeover').exists(): return '遥控接管'
        if now-self.services>1.5: return '控制权检查失败'
        if now-self.state>.2: return '姿态过期'
        if now<self.settle: return '姿态等待中，请观察真机'
        if not self.level: return '机体倾斜或定位异常'
        if not self.gate.action and not self.idle and now>=self.gate.rest_until: return '机体未静止'
        if now-self.grid>.45: return '雷达过期'
        if now-self.camera>.6: return '前摄过期'
        if self.gate.action=='nav' and (not self.nav or now-self.grid>.35): return '导航地图过期'
        if self.live and (not self.brake or not self.brake.is_alive()): return '停止监控离线'
        if self.gate.action and self.gate.action!='nav' and self.gate.action not in self.clear: return '障碍或未知区域'
        if not self.live: return '预检模式'
        return ''

    def radio(self,m):
        with self.guard:
            # Interrupt immediately. The independent C++ guard owns the
            # persistent latch and L2 release, even when no more packets arrive.
            if any(abs(v)>.20 for v in (m.lx,m.ly,m.rx,m.ry)):
                self.gate.lock('遥控器介入')

    def low(self,m):
        with self.guard:
            self.contacts=sum(v>5 for v in m.foot_force)
            self.low_stamp=clock()

    def sport(self,m):
        with self.guard:
            self.state=clock()
            self.mode=int(m.mode)
            roll,pitch,yaw=map(float,m.imu_state.rpy)
            self.pose=(float(m.position[0]),float(m.position[1]),yaw)
            self.level=(all(map(math.isfinite,self.pose)) and abs(roll)<.25 and abs(pitch)<.25
                        and self.mode in (0,1,2,3))
            upright=self.level and .22<float(m.body_height)<.42
            fresh=self.state-self.low_stamp<.15
            moving=self.gate.action is not None
            if self.mode==0:
                self.standing=bool(upright and .22<float(m.position[2])<.42
                                   and fresh and (moving or self.contacts>=3))
            else:
                self.standing=bool(upright and (moving or sum(v>5 for v in m.foot_force)>=3
                                   or (fresh and self.contacts>=3)))
            self.uncertain=upright and not self.standing
            self.idle=all(abs(v)<.05 for v in m.velocity) and abs(m.yaw_speed)<.1

    async def watch(self):
        async with ClientSession(timeout=ClientTimeout(total=.3),trust_env=False) as session:
            last=frame=None
            while True:
                try:
                    async with session.get('http://127.0.0.1:4175/data') as r:
                        d=await r.json()
                    if d['stamp']!=last:
                        clear=[a for a in STEPS if check_grid(d,a)]
                        with self.guard:
                            if self.nav: self.nav.observe(d,clock())
                            self.clear,self.grid,last=clear,clock(),d['stamp']
                except Exception:
                    self.grid=-100
                try:
                    async with session.get('http://127.0.0.1:4174/frame.jpg') as r:
                        stamp=r.headers.get('X-Frame')
                        if r.status==200 and stamp and stamp!=frame and await r.read():
                            frame,self.camera=stamp,clock()
                except Exception:
                    self.camera=-100
                await asyncio.sleep(.08)

    async def ownership(self):
        while True:
            proc=await asyncio.create_subprocess_exec('systemctl','--user','is-active',
                'go2-rc-guard','go2-dialogue',stdout=asyncio.subprocess.PIPE)
            out,_=await proc.communicate()
            self.services=clock() if out.split()==[b'active',b'inactive'] else -100
            await asyncio.sleep(.5)

    def run(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from unitree_go.msg import WirelessController,SportModeState,LowState
        from unitree_api.msg import Request
        from classic_move import ros_classic_move
        rclpy.init()
        node=rclpy.create_node('go2_trial',enable_rosout=False,start_parameter_services=False)
        for cls,topic,cb in [(WirelessController,'/wirelesscontroller',self.radio),
                             (LowState,'/lowstate',self.low),
                             (SportModeState,'/sportmodestate',self.sport)]:
            node.create_subscription(cls,topic,cb,qos_profile_sensor_data)
        if self.live:
            pub=node.create_publisher(Request,'/api/sport/request',1)
            motor=ros_classic_move(node,pub,lambda:bool(self.fault(clock())))
        next_send=0
        try:
            while rclpy.ok():
                rclpy.spin_once(node,timeout_sec=.01)
                with self.guard:
                    now=clock()
                    g=self.gate
                    fault=self.fault(now)
                    if g.action and not self.standing:
                        fault='站姿异常'
                    g.tick(now,fault)
                    self.worker=now
                    if self.pending:
                        posture,owner,token=self.pending
                        self.pending=None
                        if not g.paused and g.owner==owner and g.seq==token and not fault and posture in self.allowed() and pub.get_subscription_count():
                            msg=Request()
                            msg.header.identity.api_id=POSTURES[posture]
                            pub.publish(msg)
                            self.settle=now+5
                            g.finish(now,'姿态请求已发送，等待反馈')
                        else:
                            g.finish(now,'姿态请求取消')
                    if g.action and g.action!='nav':
                        g.progress(self.pose)
                    if g.action=='nav' and now>=next_send:
                        try:
                            velocity,reason=self.nav.step(now,self.clear)
                        except Exception:
                            velocity,reason=None,'导航计算异常'
                        if velocity is None:
                            if reason=='已到达':
                                g.finish(clock())
                                g.reason=reason
                            else:
                                g.finish(clock(),reason)
                        elif clock()-now>.08:
                            g.finish(clock(),'规划超时')
                        else:
                            g.reason=reason
                    if g.action and now>=next_send:
                        if not pub.get_subscription_count():
                            g.finish(clock(),'运动接口离线')
                        else:
                            self.pipe.send(now)
                            if not self.pipe.poll(.06) or self.pipe.recv()!=now:
                                g.lock('停止监控超时')
                                continue
                            if g.action=='nav' and clock()-now>.10:
                                g.finish(clock(),'导航输出超时')
                            g.tick(clock(),self.fault(clock()))
                            if not g.action:
                                continue
                            self.sent=True
                            motor.classicMove(*(velocity if g.action=='nav' else g.velocity(g.action)))
                            next_send=now+(.08 if g.action=='nav' else .05)
                            if motor.error:
                                g.finish(clock(),'步态切换失败')
                    if self.sent and not g.action:
                        motor.reset()
                        self.stop(pub,Request)
                        self.pipe.send(False)
        finally:
            if self.sent:
                self.stop(pub,Request)
            node.destroy_node()
            rclpy.shutdown()

    def allowed(self):
        if self.uncertain or (not self.gate.action and
                (self.sent or not self.idle or clock()<self.gate.rest_until)):
            return []
        if self.standing:
            return self.clear+['sit','down']
        if self.mode==0 and self.level and self.idle:
            return ['stand','rise']
        return []

    def stop(self,pub,cls):
        for _ in range(3):
            if Path('/tmp/go2_rc_takeover').exists():
                break
            msg=cls()
            msg.header.identity.api_id=1003
            pub.publish(msg)
            time.sleep(.025)
        self.sent=False

    def navigate(self,client,packet,now,fault):
        g=self.gate
        g.tick(now,fault)
        if (not self.live or not self.nav or g.paused or fault or self.pending or g.owner!=client
                or not self.standing or packet.get('seq')!=g.seq or now<g.rest_until
                or g.action not in (None,'nav') or (not g.action and (self.sent or not self.idle))):
            return
        try:
            error=self.nav.submit(packet,now)
        except Exception:
            error='导航初始化失败'
        if error:
            if g.action=='nav':
                g.reason='更新目标失败 · '+error
                g.seq=secrets.token_hex(12)
            else:
                g.finish(now,error)
            return
        if not g.action or packet.get('follow') is True:
            g.deadline=now+45
        g.kind=g.action='nav'
        g.reason='跟随中' if packet.get('follow') is True else '导航中'
        g.seq=secrets.token_hex(12)

    async def socket(self,req):
        if req.headers.get('Origin')!='http://127.0.0.1:4176' or req.host!='127.0.0.1:4177':
            raise web.HTTPForbidden()
        ws=web.WebSocketResponse(max_msg_size=256,heartbeat=5)
        await ws.prepare(req)
        client=secrets.token_hex(12)
        g=self.gate
        try:
            async for msg in ws:
                packet=msg.json()
                cmd=packet['cmd']
                with self.guard:
                    now=clock()
                    fault=self.fault(now)
                    if cmd=='arm' and (self.sent or self.pending or not self.allowed()):
                        cmd='ignore'
                    if packet.get('profile')!='go2-v4' and cmd not in ('ping','stop'):
                        cmd='ignore'
                    if cmd in SPEEDS and not g.owner and packet.get('seq')==g.seq:
                        g.gear=cmd
                        g.lock('档位已更新')
                    elif cmd=='pause' and g.owner==client:
                        self.pending=None
                        g.pause(now,'数据暂不可用，等待恢复')
                    elif cmd=='nav':
                        self.navigate(client,packet,now,fault)
                    elif cmd in POSTURES:
                        g.tick(now,fault)
                        if (not fault and not g.paused and g.owner==client and packet.get('seq')==g.seq
                                and not g.action and not self.pending and cmd in self.allowed()):
                            g.seq=secrets.token_hex(12)
                            self.pending=(cmd,client,g.seq)
                    elif not self.pending or cmd in ('stop','halt'):
                        if cmd=='stop' or (cmd=='halt' and g.owner==client):
                            self.pending=None
                        direction=cmd.partition(':')[2] or cmd
                        if direction not in STEPS or direction in self.allowed():
                            g.command(client,packet.get('seq'),cmd,now,fault,self.pose)
                    state=dict(map_nav=bool(self.nav and self.live),sticky=True,paused=g.paused,nav_enabled=bool(self.nav and self.live),
                        goal=self.nav.goal if self.nav and g.action=='nav' else None,
                        seq=g.seq,mode=self.mode,takeover=Path('/tmp/go2_rc_takeover').exists(),
                        fault=fault,reason=g.reason,owned=g.owner==client,
                        busy=bool(g.owner),action=g.action or (self.pending and self.pending[0]),clear=self.allowed(),live=self.live,
                        hold=bool(g.action and g.kind=='hold'),resting=now<g.rest_until,timed_ms=int(TIMED_SECONDS*1000),profile="go2-v4",gear=g.gear,speeds=SPEEDS,standing=self.standing,brake=bool(self.brake and self.brake.is_alive()))
                await ws.send_json(state)
        finally:
            with self.guard:
                if g.owner==client:
                    g.lock('连接断开')
        return ws


if __name__=='__main__':
    import argparse,fcntl
    parser=argparse.ArgumentParser()
    parser.add_argument('--live',action='store_true')
    lock=open(Path.home()/'.go2-trial.lock','a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    live=parser.parse_args().live
    navigator=None
    if live:
        from navigation import Navigator
        navigator=Navigator()
    bridge=Bridge(live,navigator)
    if bridge.live:
        ctx=multiprocessing.get_context('spawn')
        bridge.pipe,child=ctx.Pipe()
        bridge.brake=ctx.Process(target=brake_watch,args=(child,))
        bridge.brake.start()
        child.close()
    app=web.Application()
    app.router.add_get('/trial',bridge.socket)
    async def start(app):
        threading.Thread(target=bridge.run,daemon=True).start()
        app['tasks']=[asyncio.create_task(f()) for f in (bridge.watch,bridge.ownership)]
    app.on_startup.append(start)
    try:
        web.run_app(app,host='127.0.0.1',port=4177,shutdown_timeout=2)
    finally:
        if bridge.live:
            bridge.pipe.close()
            bridge.brake.join(2)
