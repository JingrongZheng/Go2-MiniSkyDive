"""Odometry-frame goals. The tracker has no ROS publishers."""
import math
import sys
from collections import deque
from pathlib import Path

import numpy as np


def clear_goal(d, x, y):
    """Require the goal and the arrival disk to be observed and uninflated."""
    u = d['center'][0] + 10*(x-d['x'])
    v = d['center'][1] + 10*(y-d['y'])
    if not (0 <= u < 60 and 0 <= v < 60):
        return False
    for j in range(math.floor(v-1.2), math.floor(v+1.2)+1):
        for i in range(math.floor(u-1.2), math.floor(u+1.2)+1):
            if math.hypot(max(i-u, 0, u-i-1), max(j-v, 0, v-j-1)) >= 1.2:
                continue
            if not (0 <= i < 60 and 0 <= j < 60) or d['grid'][60*j+i] != 0:
                return False
    return True


def obstacles(d):
    """MPPI uses body-frame physical obstacles and models the footprint itself."""
    idx = np.flatnonzero(np.asarray(d['grid']) == 254)
    dx = (idx % 60 + .5 - d['center'][0])*.1
    dy = (idx // 60 + .5 - d['center'][1])*.1
    c, s = math.cos(d['yaw']), math.sin(d['yaw'])
    return np.column_stack((dx*c+dy*s, dy*c-dx*s))


class Navigator:
    def __init__(self, factory=None, estimator=None):
        if factory is None:
            root = Path.home()/'go2-dialogue/shared/lightnav'
            sys.path.insert(0, str(root))
            from control import load_control_config, PoseVelocityEstimator
            from mppi_controller import MppiPathTracker
            cfg = load_control_config(root/'config/relative_mppi.json')
            factory = lambda: MppiPathTracker(cfg)
            estimator = PoseVelocityEstimator(.1)
        self.factory = factory
        self.estimator = estimator
        self.tracker = factory()
        self.history = deque(maxlen=32)
        self.goal = None
        self.last_stamp = None

    def observe(self, d, now):
        pose = (d['x'], d['y'], d['yaw'])
        if (not all(map(math.isfinite, (*pose, d['stamp'], d['skew'], *d['center'])))
                or abs(d['skew']) > 100 or len(d['grid']) != 3600
                or not all(v in (0, 128, 254, 255) for v in d['grid'])):
            raise ValueError('invalid map')
        if self.last_stamp is not None and d['stamp'] <= self.last_stamp:
            raise ValueError('out of order')
        if self.history:
            _, (x0,y0,a0) = self.history[-1]
            if (math.hypot(pose[0]-x0,pose[1]-y0)>.2 or
                    abs(math.remainder(pose[2]-a0,2*math.pi))>.3):
                self.history.clear()
                raise ValueError('odometry jump')
        self.velocity = self.estimator.update(pose, d['stamp'])
        self.last_stamp = d['stamp']
        self.history.append((now, pose))
        self.d, self.pose, self.time = d, pose, now

    def submit(self, packet, now):
        if not self.history or not self.estimator.ready or now-self.time > .35:
            return '定位未就绪'
        if packet.get('source') == 'map':
            x,y,stamp = (packet.get(k) for k in ('x','y','stamp'))
            if not all(type(v) in (int,float) and math.isfinite(v) for v in (x,y,stamp)):
                return '地图目标无效'
            if not -.2 <= self.last_stamp-stamp <= .55:
                return '地图已过期'
            if not .35 <= math.hypot(x-self.pose[0],y-self.pose[1]) <= 2.8:
                return '请点击 0.35–2.8 m 内的空闲格'
            return self.set_goal((x,y),now,True)
        return self.camera_goal(packet,now)

    def camera_goal(self,packet,now):
        f, l, h, stamp = (packet.get(k) for k in ('forward','left','height','frame'))
        if not all(type(v) in (float,int) and math.isfinite(v) for v in (f,l,h,stamp)):
            return '无效落点'
        if not self.history or not self.estimator.ready or now-self.time > .35:
            return '定位未就绪'
        if not 0 <= now-stamp <= 1.5:
            return '选区过期'
        if abs(h) > .05 or f <= 0 or not .35 <= math.hypot(f,l) <= 2.8:
            return '请选择 0.35–2.8 m 内的地面'
        t, (x,y,a) = min(self.history, key=lambda item: abs(item[0]-stamp))
        if abs(t-stamp) > .18:
            return '相机与定位不同步'
        c,s = math.cos(a), math.sin(a)
        return self.set_goal((x+c*f-s*l, y+s*f+c*l),now,False)

    def set_goal(self,target,now,map_goal):
        if not clear_goal(self.d,*target):
            return '落点或到达范围非空闲'
        x,y,a = self.pose
        dx,dy = target[0]-x,target[1]-y
        if not map_goal and dx*math.cos(a)+dy*math.sin(a) <= 0:
            return '目标已在身后'
        yaw = math.atan2(dy,dx)
        self.path = np.array([(x+dx*i/10,y+dy*i/10,yaw) for i in range(1,11)])
        self.tracker = self.factory()
        self.goal = target
        self.turning = map_goal and abs(math.remainder(yaw-a,2*math.pi)) > .35
        self.best_angle = math.pi
        self.turn_sign = 1 if math.remainder(yaw-a,2*math.pi)>=0 else -1
        self.best, self.progress = math.hypot(dx,dy), now
        return ''

    def step(self, now, clear):
        if now-self.time > .35 or not self.estimator.ready:
            return None, '雷达或定位过期'
        if not clear_goal(self.d,*self.goal):
            return None, '目标受阻'
        dist = math.hypot(self.goal[0]-self.pose[0], self.goal[1]-self.pose[1])
        if dist <= .12:
            return None, '已到达'
        if dist < self.best-.04:
            self.best,self.progress = dist,now
        if now-self.progress > 4:
            return None, '导航无进展'
        if self.turning:
            error = math.remainder(math.atan2(self.goal[1]-self.pose[1],
                                             self.goal[0]-self.pose[0])-self.pose[2],2*math.pi)
            if abs(error) <= .15:
                self.turning = False
                self.progress = now
            elif abs(error) < self.best_angle-.05:
                self.best_angle,self.progress = abs(error),now
        if self.turning:
            if abs(error)>math.pi-.08:
                error = self.turn_sign*abs(error)
            cmd = self.tracker.align_heading(error,self.velocity,obstacles(self.d))
            if cmd['phase']!='aligning' or cmd['vx'] or cmd['vy']:
                return None, '转向受阻或超时'
        else:
            cmd = self.tracker.compute(self.path,self.pose,self.velocity,obstacles(self.d),now)
        if not self.turning and cmd['phase'] != 'mppi_move':
            return None, 'MPPI 无安全轨迹或超时'
        x,y,w = (float(cmd[k]) for k in ('vx','vy','wz'))
        if not (0 <= x <= .30001 and y == 0 and abs(w) <= .50001 and (x or w)):
            return None, 'MPPI 输出异常'
        if (x and 'forward' not in clear) or (w and ('ccw' if w>0 else 'cw') not in clear):
            return None, '行驶方向受阻或未知'
        # Recheck the leading edge along the turning arc, including unknown cells.
        for dt in (0.0,.15,.30,.45,.60,.75,.90):
            theta = self.pose[2]+w*dt
            mid = self.pose[2]+w*dt*.5
            col = self.d['center'][0]+10*(x*dt*math.cos(mid)+.45*math.cos(theta))
            row = self.d['center'][1]+10*(x*dt*math.sin(mid)+.45*math.sin(theta))
            if not (0<=col<60 and 0<=row<60) or self.d['grid'][60*int(row)+int(col)]:
                return None, '前沿受阻或未知'
        return (x,y,w), ('转向目标' if self.turning else '导航中 · 剩余 %.2f m' % dist)
