import math
import unittest
from types import SimpleNamespace

from navigation import Navigator, clear_goal, obstacles
from trial import Bridge, STEPS


class NavigationTests(unittest.TestCase):
    def setUp(self):
        self.d=dict(x=1.,y=-1.,yaw=math.pi/2,grid=[0]*3600,center=[30,30],stamp=2.,skew=0)
        self.cmd=dict(phase='mppi_move',vx=.30,vy=0.,wz=0.)
        self.nav=Navigator(lambda:SimpleNamespace(compute=lambda *args:self.cmd),
                           SimpleNamespace(ready=True,update=lambda *args:(0,0,0)))
        self.nav.observe(self.d,1.)
        self.packet=dict(frame=1.,forward=1.,left=.2,height=.01)

    def test_frame_alignment_and_late_retarget(self):
        self.nav.observe(dict(self.d,x=1.1,stamp=2.1),1.1)
        self.assertFalse(self.nav.submit(self.packet,1.2))
        self.assertAlmostEqual(self.nav.goal[0],.8)
        self.assertAlmostEqual(self.nav.goal[1],0)
        self.assertEqual(self.nav.step(1.2,STEPS)[0],(.3,0,0))
        self.assertIsNone(self.nav.step(1.5,STEPS)[0])
        self.assertTrue(self.nav.submit(dict(self.packet,frame=.3),1.2))

    def test_map_rear_turn_and_stop(self):
        packet=dict(source='map',stamp=2.,x=1.,y=-2.)
        self.assertFalse(self.nav.submit(packet,1.05))
        self.nav.tracker.align_heading=lambda *a:dict(phase='aligning',vx=0.,vy=0.,wz=.5)
        self.assertEqual(self.nav.step(1.06,STEPS)[0],(0.,0.,.5))
        self.assertIsNone(self.nav.step(1.07,['forward'])[0])
        self.nav.pose=(1.,-1.,-math.pi/2)
        self.assertEqual(self.nav.step(1.08,STEPS)[0],(.30,0,0))
        self.assertTrue(self.nav.submit(dict(packet,stamp=1.),1.09))
        self.assertTrue(self.nav.submit(dict(packet,x=float('nan')),1.09))
        for cost in (128,254,255):
            self.d['grid'][20*60+30]=cost
            self.assertTrue(self.nav.submit(packet,1.1))

    def test_goal_disk_and_body_obstacles(self):
        for value in (128,254,255):
            self.d['grid'][40*60+29]=value
            self.assertFalse(clear_goal(self.d,.8,0))
            self.assertTrue(self.nav.submit(self.packet,1.1))
        self.d['grid'][40*60+29]=254
        f,l=obstacles(self.d)[0]
        self.assertAlmostEqual(f,1.05)
        self.assertAlmostEqual(l,.05)

    def test_stop_on_bad_goal_output_and_blockage(self):
        for patch in (dict(height=.06),dict(left=float('nan')),dict(frame=2),dict(forward=-1)):
            self.assertTrue(self.nav.submit(dict(self.packet,**patch),1.1))
        self.assertFalse(self.nav.submit(self.packet,1.1))
        self.assertIsNone(self.nav.step(1.1,[])[0])
        for k,v in [('vx',.31),('vy',.1),('wz',-.51),('vx',float('nan')),('phase','blocked')]:
            old=self.cmd[k];self.cmd[k]=v
            self.assertIsNone(self.nav.step(1.1,STEPS)[0])
            self.cmd[k]=old
        self.nav.pose=(.8,0,0)
        self.assertEqual(self.nav.step(1.1,STEPS),(None,'已到达'))

    def test_ownership_replay_replace_and_stop(self):
        b=Bridge(True,self.nav)
        b.standing=b.idle=True
        g=b.gate
        b.navigate('a',self.packet,1.,'')
        self.assertIsNone(g.action)
        g.command('a',g.seq,'arm',1.,'',None)
        p=dict(self.packet,seq=g.seq)
        b.navigate('b',p,1.01,'')
        self.assertIsNone(g.action)
        b.navigate('a',p,1.02,'')
        self.assertEqual(g.action,'nav')
        deadline=g.deadline
        b.navigate('a',dict(p,left=0),1.03,'')
        self.assertAlmostEqual(self.nav.goal[0],.8)
        b.navigate('a',dict(p,left=0,seq=g.seq),1.04,'')
        self.assertAlmostEqual(self.nav.goal[0],1.)
        self.assertEqual(deadline,g.deadline)
        # Failed retarget while navigating keeps the running valid goal alive.
        b.navigate('a',dict(p,forward=-1,seq=g.seq),1.042,'')
        self.assertEqual(g.action,'nav')
        self.assertAlmostEqual(self.nav.goal[0],1.)
        # Follow Nav updates refresh the 45 s deadline.
        b.navigate('a',dict(p,left=0,seq=g.seq,follow=True),1.045,'')
        self.assertEqual(g.action,'nav')
        self.assertGreater(g.deadline,deadline)
        g.command('a',g.seq,'forward',1.05,'',None)
        self.assertEqual(g.action,'nav')
        g.command('a',None,'stop',1.06,'',None)
        b.navigate('a',p,1.07,'')
        self.assertIsNone(g.owner)
        self.assertIsNone(g.action)
