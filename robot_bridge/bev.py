"""Read-only ROS 2 lidar preview. Requires the NX local_bev module."""
import asyncio
import math
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from aiohttp import web
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data
from local_bev import transform_utlidar_to_base, UTLIDAR_T_BASE_FROM_CLOUD


# Height bands in gravity-leveled odom ground frame (floor ~= 0 m).
SELF_X_HALF = 0.42
SELF_Y_HALF = 0.26
GROUND_Z_MIN = -0.10
GROUND_Z_MAX = 0.08
GROUND_MAX_RANGE = 3.0
OBS_Z_MIN = 0.14
OBS_Z_MAX = 1.40
OBS_RAY_RANGE = 8.0
DROP_Z_MAX = -0.15
DROP_Z_MIN = -2.00
DROP_MIN_POINTS = 2
# Only low, isolated returns just outside the side of the body need confirmation.
SIDE_MARGIN = 0.10
SIDE_WEAK_Z_MAX = 0.18
SIDE_SUPPORT_M = 0.10
SIDE_HISTORY_S = 0.20
INFLATION_CELLS = 2.0  # 20 cm at 10 cm/cell


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec * 1e-9


def level_rotation(yaw, quat=None):
    """Return 3x3 rotation from base_link to gravity-leveled robot heading frame."""
    if quat is None:
        return np.eye(3, dtype=np.float32)
    qx, qy, qz, qw = quat
    norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    if norm < 1e-6:
        return np.eye(3, dtype=np.float32)
    qx, qy, qz, qw = qx/norm, qy/norm, qz/norm, qw/norm
    r_odom = np.array([
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)],
    ], dtype=np.float32)
    cy, sy = math.cos(-yaw), math.sin(-yaw)
    r_neg_yaw = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float32)
    return r_neg_yaw @ r_odom


class Grid:
    def __init__(self):
        self.origin = None
        self.side_history = deque(maxlen=2)
        self.seen = np.full((60, 60), -np.inf)
        self.hit = np.zeros((60, 60), np.uint8)

    def update(self, points, pose, now):
        x, y, z, yaw = pose[:4]
        quat = pose[4:8] if len(pose) >= 8 else None
        origin = np.floor(np.array([x, y])*10).astype(int) - 30
        if self.origin is not None:
            dx, dy = self.origin - origin
            for a, blank in ((self.seen, -np.inf), (self.hit, 0)):
                a[:] = np.roll(a, (dy, dx), axis=(0, 1))
                a[:, :dx] = blank if dx > 0 else a[:, :dx]
                if dx < 0:
                    a[:, dx:] = blank
                if dy > 0:
                    a[:dy] = blank
                elif dy < 0:
                    a[dy:] = blank
        self.origin = origin
        c, s = math.cos(yaw), math.sin(yaw)
        rot_xy = np.array([[c, s], [-s, c]], dtype=np.float32)

        def cell(xy):
            world = xy @ rot_xy + [x, y]
            return np.floor(world*10).astype(np.int32) - origin

        base = transform_utlidar_to_base(points)
        if len(base):
            base = base[np.isfinite(base).all(axis=1)]
            not_self = (np.abs(base[:, 0]) > SELF_X_HALF) | (np.abs(base[:, 1]) > SELF_Y_HALF)
            base = base[not_self]

        r_level = level_rotation(yaw, quat)
        lvl = base @ r_level.T if len(base) else np.empty((0, 3), dtype=np.float32)
        h = lvl[:, 2] + z if len(lvl) else np.empty((0,), dtype=np.float32)

        in_ray_box = (np.abs(lvl[:, 0]) <= OBS_RAY_RANGE) & (np.abs(lvl[:, 1]) <= OBS_RAY_RANGE) if len(lvl) else np.empty((0,), dtype=bool)
        obs = in_ray_box & (h >= OBS_Z_MIN) & (h <= OBS_Z_MAX)
        obs_xy = lvl[obs, :2]
        weak = ((np.abs(base[obs, 0]) <= SELF_X_HALF) &
                (np.abs(base[obs, 1]) <= SELF_Y_HALF + SIDE_MARGIN) &
                (h[obs] <= SIDE_WEAK_Z_MAX))
        pending = np.zeros(len(obs_xy), dtype=bool)
        # Match in odometry metres, not rolling cell indices. Count observations
        # before ray clearing so rejected points cannot clear an older obstacle.
        world = obs_xy @ rot_xy + [x, y]
        for i in np.flatnonzero(weak):
            col, row = cell(obs_xy[i])
            if self.hit[row, col]:
                continue
            delta = obs_xy - obs_xy[i]
            if np.count_nonzero(np.einsum('ij,ij->i', delta, delta) <= SIDE_SUPPORT_M**2) >= 2:
                continue
            pending[i] = not any(
                0 < now-t <= SIDE_HISTORY_S and
                np.any(np.sum((previous-world[i])**2, axis=1) <= SIDE_SUPPORT_M**2)
                for t, previous in self.side_history)
        self.side_history.append((now, world[weak]))
        tentative = cell(obs_xy[pending])
        obs_xy = obs_xy[~pending]
        drop_xy = lvl[(h >= DROP_Z_MIN) & (h <= DROP_Z_MAX), :2]
        gnd_mask = (h >= GROUND_Z_MIN) & (h <= GROUND_Z_MAX) & (lvl[:, 0]**2 + lvl[:, 1]**2 <= GROUND_MAX_RANGE**2) if len(lvl) else np.empty((0,), dtype=bool)
        gnd_xy = lvl[gnd_mask, :2]

        # Clear stale dynamic obstacles strictly along rays to farther obstacles,
        # without marking ungrounded intermediate cells as observed free space.
        sensor = (UTLIDAR_T_BASE_FROM_CLOUD @ r_level.T)[:2]
        if len(obs_xy):
            delta = obs_xy - sensor
            angle = np.floor(np.arctan2(delta[:, 1], delta[:, 0])*180/np.pi)
            order = np.argsort(np.sum(delta**2, axis=1))
            nearest = order[np.unique(angle[order], return_index=True)[1]]
            ends = cell(obs_xy[nearest])
            rays = np.zeros_like(self.hit)
            start = tuple(map(int, cell(sensor)))
            for end in ends:
                cv2.line(rays, start, tuple(map(int, end)), 1)
            cleared = (rays > 0) & (self.hit > 0)
            self.hit[cleared] = 0
            self.seen[cleared] = -np.inf

        # Direct trusted ground returns confirm observed free space and clear old hits.
        if len(gnd_xy):
            gnd_cells = cell(gnd_xy)
            valid_gnd = gnd_cells[((gnd_cells >= 0) & (gnd_cells < 60)).all(axis=1)]
            if len(valid_gnd):
                self.hit[valid_gnd[:, 1], valid_gnd[:, 0]] = 0
                self.seen[valid_gnd[:, 1], valid_gnd[:, 0]] = now

        # Obstacles and drop-offs override ground returns within the same frame.
        if len(obs_xy):
            obs_cells = cell(obs_xy)
            valid_obs = obs_cells[((obs_cells >= 0) & (obs_cells < 60)).all(axis=1)]
            if len(valid_obs):
                self.hit[valid_obs[:, 1], valid_obs[:, 0]] = 1
                self.seen[valid_obs[:, 1], valid_obs[:, 0]] = now

        if len(drop_xy):
            drop_cells = cell(drop_xy)
            valid_drop = drop_cells[((drop_cells >= 0) & (drop_cells < 60)).all(axis=1)]
            if len(valid_drop):
                drop_counts = np.zeros_like(self.hit, dtype=np.int32)
                np.add.at(drop_counts, (valid_drop[:, 1], valid_drop[:, 0]), 1)
                drop_mask = drop_counts >= DROP_MIN_POINTS
                self.hit[drop_mask] = 1
                self.seen[drop_mask] = now

        # Discard earlier ground evidence at a tentative hit. Only a later
        # direct ground return may restore free space. Never erase a drop.
        if len(tentative):
            cols, rows = tentative.T
            unconfirmed = self.hit[rows, cols] == 0
            self.seen[rows[unconfirmed], cols[unconfirmed]] = -np.inf

        unknown = now - self.seen >= 3
        self.hit[unknown] = 0
        if self.hit.any():
            distance = cv2.distanceTransform(1-self.hit, cv2.DIST_L2, 5)
            grid = np.where(distance <= INFLATION_CELLS, 128, 0).astype(np.uint8)
        else:
            grid = np.zeros((60, 60), np.uint8)
        grid[self.hit > 0] = 254
        grid[unknown] = 255
        return dict(side_pending=int(pending.sum()), grid=grid.ravel().tolist(), center=([x*10,y*10]-origin).tolist(),
                    x=x, y=y, height=z, yaw=yaw, level_rotation=r_level.tolist())


class Feed:
    def __init__(self):
        self.poses = deque(maxlen=100)
        self.grid = Grid()
        self.latest = None
        self.last = -1

    def odom(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        vals = (p.x, p.y, p.z, yaw, q.x, q.y, q.z, q.w)
        if np.isfinite(vals).all() and (q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w) > 1e-6:
            self.poses.append((stamp(msg), time.monotonic(), vals))

    def cloud(self, msg):
        now, t = time.monotonic(), stamp(msg)
        if not self.poses or msg.header.frame_id != 'utlidar_lidar' or t <= self.last:
            return
        ts, received, pose = min(self.poses, key=lambda a: abs(a[0]-t))
        if abs(ts-t) > .15 or now-received > .4 or not msg.width:
            return
        if msg.is_bigendian or msg.height != 1 or any(
                (f.name,f.offset,f.datatype) != (name,i*4,7)
                for i,(f,name) in enumerate(zip(msg.fields,'xyz'))) or len(msg.fields)<3:
            return
        pts = np.ndarray((msg.width,3), '<f4', msg.data, strides=(msg.point_step,4))
        if not np.isfinite(pts).all(axis=1).any():
            return
        if t-self.last > .8:
            self.grid = Grid()
        frame = self.grid.update(pts, pose, now)
        self.latest = now, dict(frame, stamp=t, skew=round((ts-t)*1000))
        self.last = t

    async def data(self, request):
        if not self.latest or time.monotonic()-self.latest[0] > .6:
            raise web.HTTPServiceUnavailable()
        return web.json_response(self.latest[1], headers={'Cache-Control':'no-store'})


async def main():
    rclpy.init()
    node = rclpy.create_node('go2_readonly_bev', enable_rosout=False, start_parameter_services=False)
    feed = Feed()
    for cls, topic, callback in [(Odometry,'/utlidar/robot_odom',feed.odom),
                                 (PointCloud2,'/utlidar/cloud',feed.cloud)]:
        node.create_subscription(cls, topic, callback, qos_profile_sensor_data)
    app = web.Application()
    async def page(request):
        return web.FileResponse(Path(__file__).with_name('bev.html'))
    app.router.add_get('/',page)
    app.router.add_get('/data',feed.data)
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner,'127.0.0.1',4175).start()
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0)
            await asyncio.sleep(.002)
    finally:
        await runner.cleanup()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    asyncio.run(main())
