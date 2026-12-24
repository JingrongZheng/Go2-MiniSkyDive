import unittest
from trial import Gate, Bridge, check_grid, STEPS, POSTURES
from types import SimpleNamespace


class TrialTests(unittest.TestCase):
    def setUp(self):
        self.g = Gate()
        self.pose = (0,0,0)
        self.g.command('a',self.g.seq,'arm',0,'',self.pose)

    def test_exclusive_and_replay(self):
        seq = self.g.seq
        self.g.command('b',seq,'forward',.1,'',self.pose)
        self.assertIsNone(self.g.action)
        self.g.command('a',seq,'forward',.1,'',self.pose)
        self.assertEqual(self.g.action,'forward')
        self.g.command('b',None,'stop',.2,'',self.pose)
        self.g.command('a',seq,'forward',.3,'',self.pose)
        self.assertIsNone(self.g.owner)
        self.assertIsNone(self.g.action)

    def test_idle_keeps_owner_and_rotates_stale_commands(self):
        g=self.g
        for n in range(1,1201):
            g.command('a',g.seq,'ping',n*.1,'',self.pose)
        self.assertEqual(g.owner,'a')
        self.assertFalse(g.paused)
        seq=g.seq
        g.tick(122,'')
        self.assertEqual(g.owner,'a')
        self.assertTrue(g.paused)
        self.assertNotEqual(seq,g.seq)
        g.command('a',g.seq,'forward',122.01,'',self.pose)
        self.assertIsNone(g.action)
        g.command('a',g.seq,'ping',122.02,'',self.pose)
        g.command('a',seq,'forward',122.03,'',self.pose)
        self.assertIsNone(g.action)
        g.command('a',g.seq,'forward',122.04,'',self.pose)
        self.assertEqual(g.action,'forward')
        g.pause(122.05)
        self.assertEqual(g.owner,'a')
        self.assertIsNone(g.action)
        self.assertTrue(g.paused)

    def test_idle_sensor_delay_and_takeover(self):
        g=self.g
        g.tick(.2,'雷达过期')
        self.assertTrue(g.paused)
        self.assertEqual(g.owner,'a')
        g.tick(.3,'遥控接管')
        self.assertIsNone(g.owner)

    def test_lease_cannot_be_revived(self):
        self.g.command('a',self.g.seq,'forward',.1,'',self.pose)
        self.g.command('a',self.g.seq,'ping',.36,'',self.pose)
        self.assertEqual(self.g.owner,'a')
        self.assertTrue(self.g.paused)
        self.assertIsNone(self.g.action)

    def test_takeover(self):
        self.g.command('a',self.g.seq,'cw',.1,'',self.pose)
        self.g.tick(.15,'takeover')
        self.g.tick(.2,'')
        self.assertIsNone(self.g.action)
        self.assertIsNone(self.g.owner)

    def test_distance(self):
        self.g.command('a',self.g.seq,'back',.1,'',self.pose)
        self.g.progress((-.2,0,0))
        self.assertEqual(self.g.action,"back")
        self.g.progress((-.3,0,0))
        self.assertIsNone(self.g.action)

    def test_invalid_hold_is_rejected(self):
        g=self.g
        for cmd in ('hold:cw90','renew','timed:forward:9000'):
            g.command('a',g.seq,cmd,.01,'',self.pose)
            self.assertIsNone(g.action)

    def test_hold_needs_separate_renewal(self):
        g=self.g
        g.command('a',g.seq,'hold:forward',.01,'',self.pose)
        self.assertEqual(g.action,'forward')
        g.command('a',g.seq,'ping',.22,'',self.pose)
        g.command('b',g.seq,'renew',.23,'',self.pose)
        g.command('a','stale','renew',.24,'',self.pose)
        g.command('a',g.seq,'renew',.32,'',self.pose)
        self.assertIsNone(g.action)
        self.assertEqual(g.owner,'a')
        old=g.seq
        g.command('a',old,'renew',.33,'',self.pose)
        self.assertIsNone(g.action)
        for t in (.4,.6,.8):
            g.command('a',g.seq,'ping',t,'',self.pose)
        g.command('a',g.seq,'forward',.9,'',self.pose)
        self.assertEqual(g.action,'forward')

    def test_hold_release_fault_and_limit(self):
        for event in ('release','fault','limit','heartbeat'):
            g=Gate()
            g.command('a',g.seq,'arm',0,'',self.pose)
            g.command('a',g.seq,'hold:back',0,'',self.pose)
            for n in range(1,100 if event=='limit' else 6):
                if event!='heartbeat':
                    g.command('a',g.seq,'ping',n*.1,'',self.pose)
                g.command('a',g.seq,'renew',n*.1,'',self.pose)
            if event!='heartbeat': self.assertEqual(g.action,'back')
            if event=='release': g.command('a',g.seq,'release',.51,'',self.pose)
            if event=='fault': g.tick(.51,'takeover')
            if event=='limit': g.tick(10,'')
            self.assertIsNone(g.action)
            self.assertEqual(g.owner,None if event=='fault' else 'a')

    def test_repeat_motion_without_rearming(self):
        g=self.g
        for i,reason in enumerate(('长按续期超时','障碍或未知区域','雷达过期','姿态等待中，请观察真机','机体未静止')):
            now=i+0.01
            g.command('a',g.seq,'ping',now,'',self.pose)
            g.command('a',g.seq,'ping',now+.01,'',self.pose)
            token=g.seq
            g.command('a',token,'hold:forward',now+.02,'',self.pose)
            self.assertEqual(g.action,'forward')
            g.command('a',token,'renew',now+.1,'',self.pose)
            g.tick(now+.2,reason)
            self.assertIsNone(g.action)
            self.assertEqual(g.owner,'a')
            self.assertNotEqual(token,g.seq)
            g.command('a',token,'renew',now+.21,'',self.pose)
            self.assertIsNone(g.action)
        g.command('a',g.seq,'halt',4.25,'',self.pose)
        self.assertEqual(g.owner,'a')
        g.command('a',g.seq,'stop',4.26,'',self.pose)
        self.assertIsNone(g.owner)

    def test_fixed_duration(self):
        g=self.g
        g.command('a',g.seq,'timed:cw',0,'',self.pose)
        for n in range(1,13):
            g.command('a',g.seq,'ping',n*.2,'',self.pose)
            self.assertEqual(g.action,'cw')
        g.tick(2.5,'')
        self.assertEqual(g.owner,'a')
        self.assertIsNone(g.action)
        for t in (2.6,2.8,3.0):
            g.command('a',g.seq,'ping',t,'',self.pose)
            g.command('a',g.seq,'forward',t,'',self.pose)
            self.assertEqual(g.action,'forward' if t==3 else None)

    def test_inactivity(self):
        for i in range(1,301):
            self.g.command('a',self.g.seq,'ping',i*.2,'',self.pose)
        self.assertEqual(self.g.owner,'a')
        self.g.command('a',self.g.seq,'stop',60.01,'',self.pose)
        self.assertIsNone(self.g.owner)

    def test_low_pressure(self):
        b=Bridge(True)
        m=SimpleNamespace(mode=0,imu_state=SimpleNamespace(rpy=[0]*3),position=[0,0,.3],
            velocity=[0]*3,yaw_speed=0,body_height=.32,foot_force=[0]*4)
        b.low(SimpleNamespace(foot_force=[40]*4))
        b.sport(m)
        self.assertTrue(b.standing)
        b.low_stamp-=1
        b.sport(m)
        self.assertFalse(b.standing)
        self.assertEqual(b.allowed(),[])

    def test_timed_early_stop(self):
        for event in ('stop','timeout','takeover'):
            g=Gate()
            g.command('a',g.seq,'arm',0,'',self.pose)
            g.command('a',g.seq,'timed:forward',.01,'',self.pose)
            self.assertEqual(g.action,'forward')
            if event=='stop':
                g.command('a',None,'stop',.1,'',self.pose)
            else:
                g.tick(.36 if event=='timeout' else .1,'takeover' if event=='takeover' else '')
            self.assertEqual(g.owner,'a' if event=='timeout' else None)
            self.assertIsNone(g.action)

    def test_watchdog_loss(self):
        b=Bridge(True)
        b.worker=10
        from unittest.mock import patch
        with patch('trial.Path.exists',return_value=False):
            self.assertEqual(b.fault(10),'控制权检查失败')
            b.services=b.state=b.grid=b.camera=10
            b.level=b.idle=True
            self.assertEqual(b.fault(10),'停止监控离线')
            self.assertEqual(b.fault(10.4),'运动监控离线')

    def test_event_only_takeover(self):
        from unittest.mock import patch
        b=Bridge(True)
        b.brake=SimpleNamespace(is_alive=lambda: True)
        b.level=b.idle=b.standing=True
        b.clear=['forward']
        g=b.gate
        with patch('trial.Path.exists',return_value=False) as flag:
            for now in (1,30):
                b.worker=b.state=b.camera=b.services=b.grid=now
                self.assertEqual(b.fault(now),'')
            g.command('a',g.seq,'arm',30,'',self.pose)
            g.command('a',g.seq,'forward',30.01,'',self.pose)
            self.assertEqual(g.action,'forward')
            b.radio(SimpleNamespace(lx=.3,ly=0,rx=0,ry=0))
            self.assertIsNone(g.owner)
            flag.return_value=True
            self.assertEqual(b.fault(30.02),'遥控接管')
            b.radio(SimpleNamespace(lx=0,ly=0,rx=0,ry=0))
            self.assertEqual(b.fault(30.03),'遥控接管')
            flag.return_value=False
            self.assertEqual(b.fault(30.04),'')
            self.assertIsNone(g.action)
            self.assertIsNone(g.owner)

    def test_turn_wrap(self):
        self.g.command('a',self.g.seq,'ccw90',.1,'',(0,0,3.1))
        self.g.progress((0,0,-3.1))
        self.assertEqual(self.g.action,'ccw90')
        self.g.progress((0,0,-1.5))
        self.assertIsNone(self.g.action)
        self.assertEqual(self.g.owner,'a')

    def test_output(self):
        b=Bridge(False)
        b.mode=0
        b.level=b.idle=True
        self.assertFalse(set(STEPS).intersection(b.allowed()))
        b.standing=True
        b.clear=['forward']
        self.assertNotIn('back',b.allowed())
        self.assertEqual(b.gate.velocity('forward'),(.25,0,0))
        self.assertLess(b.gate.velocity('cw90')[2],0)
        self.assertEqual(POSTURES['down'],1005)
        sent=[]
        pub=SimpleNamespace(publish=lambda msg:sent.append(msg.header.identity.api_id))
        def request():
            return SimpleNamespace(header=SimpleNamespace(identity=SimpleNamespace()))
        from unittest.mock import patch
        with patch('trial.Path.exists',return_value=False):
            b.stop(pub,request)
        self.assertEqual(sent,[1003]*3)

    def test_gears(self):
        import math
        for gear,linear,angular in [('normal',.25,.3),('fast',.4,.6)]:
            for cmd,velocity,duration in [
                ('forward',(linear,0,0),.3/linear),('back',(-linear,0,0),.3/linear),
                ('right',(0,-linear,0),.2/linear),('left',(0,linear,0),.2/linear),
                ('cw',(0,0,-angular),math.pi/12/angular),
                ('ccw90',(0,0,angular),math.pi/2/angular)]:
                for prefix in ('','timed:'):
                    g=Gate()
                    g.gear=gear
                    g.command('a',g.seq,'arm',0,'',self.pose)
                    g.command('a',g.seq,prefix+cmd,.1,'',self.pose)
                    self.assertEqual(g.velocity(g.action),velocity)
                    self.assertAlmostEqual(g.deadline-.1,2.5 if prefix else duration)

    def test_grid(self):
        # Center-point path: side cell at y=+0.30 m does not block forward (20 cm inflation handles width).
        d=dict(center=[30.5,30.5],yaw=0,grid=[0]*3600)
        d['grid'][33*60+35]=128
        self.assertTrue(check_grid(d,'forward'))
        for cost in [255,254,128]:
            d=dict(center=[30.5,30.5],yaw=0,grid=[0]*3600)
            d['grid'][30*60+35]=cost
            self.assertFalse(check_grid(d,'forward'))
            self.assertTrue(check_grid(d,'back'))
        # Left/right center-point paths are independent.
        d=dict(center=[30.5,30.5],yaw=0,grid=[0]*3600)
        d['grid'][34*60+30]=254
        self.assertFalse(check_grid(d,'left'))
        self.assertTrue(check_grid(d,'right'))

    def test_turn_checks_are_directional(self):
        # Front-right obstacle blocks D (cw) only; A (ccw) stays clear.
        d=dict(center=[30.5,30.5],yaw=0,grid=[0]*3600)
        d['grid'][26*60+34]=254  # x=+0.35, y=-0.45 -> front-right
        self.assertFalse(check_grid(d,'cw'))
        self.assertFalse(check_grid(d,'cw90'))
        self.assertTrue(check_grid(d,'ccw'))
        self.assertTrue(check_grid(d,'ccw90'))
        # Front-left obstacle blocks A (ccw) only; D (cw) stays clear.
        d=dict(center=[30.5,30.5],yaw=0,grid=[0]*3600)
        d['grid'][34*60+34]=254  # x=+0.35, y=+0.35 -> front-left
        self.assertFalse(check_grid(d,'ccw'))
        self.assertTrue(check_grid(d,'cw'))
        # Rear-right obstacle blocks A (tail swings right); D stays clear.
        d=dict(center=[30.5,30.5],yaw=0,grid=[0]*3600)
        d['grid'][26*60+26]=254  # x=-0.45, y=-0.45 -> rear-right
        self.assertFalse(check_grid(d,'ccw'))
        self.assertTrue(check_grid(d,'cw'))
        # Rear-left obstacle blocks D (tail swings left); A stays clear.
        d=dict(center=[30.5,30.5],yaw=0,grid=[0]*3600)
        d['grid'][34*60+26]=254  # x=-0.45, y=+0.35 -> rear-left
        self.assertFalse(check_grid(d,'cw'))
        self.assertTrue(check_grid(d,'ccw'))


if __name__=='__main__':
    unittest.main()
