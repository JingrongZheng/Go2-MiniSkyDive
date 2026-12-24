import importlib.util
import math
import sys
import types
import unittest

import numpy as np


def _load_bev():
    """Import bev.py with lightweight stubs when ROS 2 / local_bev are absent."""
    needed = ('rclpy', 'rclpy.qos', 'aiohttp', 'nav_msgs', 'nav_msgs.msg',
              'sensor_msgs', 'sensor_msgs.msg', 'local_bev')
    added = []
    for mod_name in needed:
        if mod_name in sys.modules:
            continue
        root = mod_name.split('.')[0]
        if root != 'local_bev' and root not in sys.modules and importlib.util.find_spec(root) is not None:
            continue
        mod = types.ModuleType(mod_name)
        if mod_name == 'rclpy.qos':
            mod.qos_profile_sensor_data = None
        elif mod_name == 'aiohttp':
            mod.web = types.SimpleNamespace(HTTPServiceUnavailable=Exception)
        elif mod_name == 'nav_msgs.msg':
            mod.Odometry = object
        elif mod_name == 'sensor_msgs.msg':
            mod.PointCloud2 = object
        elif mod_name == 'local_bev':
            mod.transform_utlidar_to_base = lambda pts: np.asarray(pts, dtype=np.float32)
            mod.UTLIDAR_T_BASE_FROM_CLOUD = np.array([0.28216, 0.0, 0.0], dtype=np.float32)
        sys.modules[mod_name] = mod
        added.append(mod_name)
    try:
        import bev
        return bev
    finally:
        for mod_name in added:
            sys.modules.pop(mod_name, None)


bev = _load_bev()


def _cell(frame, wx, wy):
    col = int(math.floor(wx * 10)) + 30
    row = int(math.floor(wy * 10)) + 30
    return frame['grid'][row * 60 + col]


class BevMappingTests(unittest.TestCase):
    def test_side_singleton_and_repeat_across_cell_boundary(self):
        for side in (-1, 1):
            g = bev.Grid()
            pose = (0, 0, .31, 0)
            q = np.array([[-.074, side*.270, -.167]], np.float32)
            floor = np.array([[-.074, side*.27, -.31], [-.074, side*.37, -.31]], np.float32)
            first = g.update(np.vstack([q, floor]), pose, 1)
            self.assertEqual(first['side_pending'], 1)
            self.assertEqual(_cell(first, -.074, side*.27), 255)
            self.assertEqual(_cell(first, -.074, side*.37), 0)
            self.assertNotIn(254, first['grid'])
            second = g.update(floor, pose, 1.06)
            self.assertEqual(_cell(second, -.074, side*.27), 0)
            repeated = g.update(np.array([[-.115, side*.306, -.168]], np.float32), pose, 1.13)
            self.assertEqual(_cell(repeated, -.115, side*.306), 254)

    def test_side_strong_cluster_expiration_and_drop(self):
        pose = (0, 0, .31, 0)
        q = [-.074, -.270, -.167]
        for pts in ([q, [-.09,-.29,-.166]], [[-.074,-.27,-.08]],
                    [q,[-.074,-.27,-.6],[-.075,-.27,-.6]]):
            frame = bev.Grid().update(np.array(pts,np.float32),pose,1)
            self.assertEqual(_cell(frame,-.074,-.27),254)
        g=bev.Grid()
        for t in (1.,1.3):
            self.assertNotIn(254,g.update(np.array([q],np.float32),pose,t)['grid'])
        for x,y in ((.5,-.27),(-.075,-.41)):
            frame=bev.Grid().update(np.array([[x,y,-.167]],np.float32),pose,1)
            self.assertEqual(_cell(frame,x,y),254)

    def test_no_old_ground_reuse_after_unconfirmed_hit(self):
        pose=(0,0,.31,0)
        g=bev.Grid()
        floor=np.array([[-.074,-.27,-.31]],np.float32)
        g.update(floor,pose,1.)
        g.update(np.array([[-.074,-.27,-.167]],np.float32),pose,1.06)
        blind=g.update(np.empty((0,3),np.float32),pose,1.13)
        self.assertEqual(_cell(blind,-.074,-.27),255)
        observed=g.update(floor,pose,1.20)
        self.assertEqual(_cell(observed,-.074,-.27),0)

    def test_side_history_tracks_odometry_and_not_robot(self):
        q=np.array([[-.074,-.270,-.167]],np.float32)
        g=bev.Grid()
        g.update(q,(0,0,.31,0),1.)
        moved=g.update(q,(.2,0,.31,0),1.06)
        self.assertEqual(moved['side_pending'],1)
        q[0,0]-=.12
        same=g.update(q,(.32,0,.31,0),1.12)
        self.assertEqual(same['side_pending'],0)
        self.assertIn(254,same['grid'])

    def test_ground_only_rear_marks_free_and_keeps_blind_spot_unknown(self):
        g = bev.Grid()
        # Standing pose z=0.31 m; floor points behind robot at x in [-1.0, -0.5], z=-0.32 m (h=-0.01 m)
        xs = np.linspace(-1.0, -0.5, 11)
        ys = np.linspace(-0.3, 0.3, 7)
        xx, yy = np.meshgrid(xs, ys)
        pts = np.column_stack([xx.ravel(), yy.ravel(), np.full(xx.size, -0.32)]).astype(np.float32)
        frame = g.update(pts, (0.0, 0.0, 0.31, 0.0), now=1.0)
        self.assertEqual(_cell(frame, -0.65, 0.05), 0)
        self.assertEqual(_cell(frame, -0.95, 0.05), 0)
        # Unobserved region beyond ground returns stays unknown (255)
        self.assertEqual(_cell(frame, -2.05, 0.05), 255)
        # Self-mask area under robot stays unknown (255)
        self.assertEqual(_cell(frame, 0.05, 0.05), 255)

    def test_obstacle_overrides_ground_and_inflates_20cm(self):
        g = bev.Grid()
        xs = np.linspace(0.5, 2.0, 31)
        ys = np.linspace(-0.6, 0.6, 25)
        xx, yy = np.meshgrid(xs, ys)
        floor = np.column_stack([xx.ravel(), yy.ravel(), np.full(xx.size, -0.31)])
        obs = np.array([[1.25, 0.05, 0.05]], dtype=np.float32)  # h = 0.36 m -> obstacle
        pts = np.vstack([floor, obs]).astype(np.float32)
        frame = g.update(pts, (0.0, 0.0, 0.31, 0.0), now=1.0)
        self.assertEqual(_cell(frame, 1.25, 0.05), 254)
        # 20 cm away (2 cells) is inflated (128)
        self.assertEqual(_cell(frame, 1.05, 0.05), 128)
        self.assertEqual(_cell(frame, 1.25, 0.25), 128)
        # 30 cm away (3 cells) is free (0)
        self.assertEqual(_cell(frame, 0.95, 0.05), 0)

    def test_cliff_and_ungrounded_gap_never_become_free(self):
        g = bev.Grid()
        # Distant wall at x=2.0 m with NO floor points in between (e.g., over a stairwell)
        wall = np.array([[2.05, 0.05, 0.10]], dtype=np.float32)
        # Two drop-off points at x=0.85 m, h = -0.25 m (z = -0.56 with pose z=0.31)
        drop = np.array([[0.85, 0.05, -0.56], [0.86, 0.04, -0.58]], dtype=np.float32)
        # Single stray below-floor noise point at x=1.55 m should be ignored
        noise = np.array([[1.55, 0.05, -0.56]], dtype=np.float32)
        pts = np.vstack([wall, drop, noise]).astype(np.float32)
        frame = g.update(pts, (0.0, 0.0, 0.31, 0.0), now=1.0)
        self.assertEqual(_cell(frame, 2.05, 0.05), 254)
        self.assertEqual(_cell(frame, 0.85, 0.05), 254)
        # Gap between robot and distant wall stays unknown (255), never falsely cleared to 0
        self.assertEqual(_cell(frame, 1.35, 0.05), 255)
        self.assertEqual(_cell(frame, 1.55, 0.05), 255)

    def test_pitch_leveling_keeps_flat_floor_as_ground(self):
        g = bev.Grid()
        pitch = math.radians(8.0)  # nose-down pitch
        qy, qw = math.sin(pitch / 2), math.cos(pitch / 2)
        # True world floor points at z_world = 0 -> relative to base_link at z=0.31: v_odom = [x, 0, -0.31]
        # Rotate into pitched base_link via R_y(-pitch)
        c, s = math.cos(pitch), math.sin(pitch)
        pts = []
        for wx in np.linspace(0.6, 2.4, 19):
            bx = c * wx - s * (-0.31)
            bz = s * wx + c * (-0.31)
            pts.append([bx, 0.05, bz])
        frame = g.update(np.array(pts, dtype=np.float32), (0.0, 0.0, 0.31, 0.0, 0.0, qy, 0.0, qw), now=1.0)
        # Even at 2.35 m (where un-leveled z would deviate by +33 cm), leveled floor stays free (0)
        self.assertEqual(_cell(frame, 2.35, 0.05), 0)

    def test_stale_obstacle_clears_to_unknown_without_ground_and_free_with_ground(self):
        g = bev.Grid()
        # Frame 1: obstacle at x=1.05 m
        obs1 = np.array([[1.05, 0.05, 0.10]], dtype=np.float32)
        f1 = g.update(obs1, (0.0, 0.0, 0.31, 0.0), now=1.0)
        self.assertEqual(_cell(f1, 1.05, 0.05), 254)
        # Frame 2: obstacle gone, far wall at 2.25 m clears ray, but NO ground return at 1.05 m
        wall = np.array([[2.25, 0.05, 0.10]], dtype=np.float32)
        f2 = g.update(wall, (0.0, 0.0, 0.31, 0.0), now=1.2)
        self.assertEqual(_cell(f2, 1.05, 0.05), 255)
        # Frame 3: ground return lands at 1.05 m -> now confirmed free (0)
        floor = np.array([[1.05, 0.05, -0.31]], dtype=np.float32)
        f3 = g.update(floor, (0.0, 0.0, 0.31, 0.0), now=1.3)
        self.assertEqual(_cell(f3, 1.05, 0.05), 0)


if __name__ == '__main__':
    unittest.main()
