#!/usr/bin/env python3
"""Read-only probe: once the robot has been still for --still-sec (sim seconds) report the global /
local costmap cost under the robot, the nearest lethal cell, and what blocks the way.
Publishes nothing. usage: costmap_probe.py --still-sec 25 --timeout 400 > probe.txt"""
import argparse, math, subprocess, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
import tf2_ros

ap = argparse.ArgumentParser(); ap.add_argument('--still-sec', type=float, default=25.0); ap.add_argument('--timeout', type=float, default=400.0)
a = ap.parse_args()


class P(Node):
    def __init__(self):
        super().__init__('costmap_probe', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        qv = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.g = None; self.l = None; self.gt = None; self.still_since = None; self.last = None
        for t, attr in (('/global_costmap/costmap', 'g'), ('/local_costmap/costmap', 'l')):
            self.create_subscription(OccupancyGrid, t, lambda m, attr=attr: setattr(self, attr, m), q)
            self.create_subscription(OccupancyGrid, t, lambda m, attr=attr: setattr(self, attr, m), qv)
        self.create_subscription(Odometry, '/ground_truth/world_odom', self.cb_gt, 20)
        self.tfb = tf2_ros.Buffer(); tf2_ros.TransformListener(self.tfb, self)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb_gt(self, m):
        p = m.pose.pose.position
        if self.last is None or math.hypot(p.x - self.last[0], p.y - self.last[1]) > 0.003:
            self.still_since = self.now()
        self.last = (p.x, p.y); self.gt = m


def cost_at(m, x, y):
    i = int((x - m.info.origin.position.x) / m.info.resolution); j = int((y - m.info.origin.position.y) / m.info.resolution)
    if 0 <= i < m.info.width and 0 <= j < m.info.height:
        return m.data[j * m.info.width + i], i, j
    return None, i, j


def report(n, name, m, x, y):
    c, i, j = cost_at(m, x, y)
    a_ = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
    jj, ii = np.nonzero(a_ >= 99)       # inscribed + lethal
    res = m.info.resolution
    if len(ii):
        d = np.hypot((ii - i) * res, (jj - j) * res); k = int(d.argmin())
        near = f'nearest cost>=99 cell {d[k]:.2f} m away'
    else:
        near = 'no cost>=99 cells'
    # free-ish disc: how large a radius around the robot has cost < 99?
    rad = 0.0
    for r in np.arange(0.05, 1.5, 0.05):
        ring = [(ii_, jj_) for ii_, jj_ in ((i + int(r / res * math.cos(t)), j + int(r / res * math.sin(t))) for t in np.linspace(0, 2 * math.pi, 48, endpoint=False))
                if 0 <= ii_ < m.info.width and 0 <= jj_ < m.info.height]
        if any(a_[jj_, ii_] >= 99 for ii_, jj_ in ring):
            break
        rad = r
    # headings: straight-ahead corridor length (robot yaw from TF)
    print(f'[{name}] cost under robot = {c}; {near}; largest radius with no cost>=99 = {rad:.2f} m; grid {m.info.width}x{m.info.height} @ {res} m', flush=True)


rclpy.init(); n = P(); t0 = time.monotonic()
while time.monotonic() - t0 < a.timeout:
    rclpy.spin_once(n, timeout_sec=0.05)
    if n.gt is not None and n.still_since is not None and n.now() - n.still_since > a.still_sec and n.g is not None and n.l is not None and n.now() > 30:
        break
else:
    print('probe timeout: robot never stayed still'); raise SystemExit
p = n.gt.pose.pose.position
print(f'sim t={n.now():.1f}  robot GT world=({p.x:.2f},{p.y:.2f}); still for {n.now() - n.still_since:.0f} sim-s', flush=True)
try:
    tr = n.tfb.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform.translation
    print(f'map pose=({tr.x:.2f},{tr.y:.2f})')
    report(n, 'global_costmap', n.g, tr.x, tr.y); report(n, 'local_costmap', n.l, tr.x, tr.y)
except Exception as e:
    print('tf failed', e)
for node, keys in (('/global_costmap/global_costmap', ['robot_radius', 'footprint', 'inflation_layer.inflation_radius', 'inflation_layer.cost_scaling_factor', 'resolution']),
                   ('/controller_server', ['FollowPath.allow_reversing', 'FollowPath.use_rotate_to_heading', 'FollowPath.min_approach_linear_velocity', 'progress_checker.required_movement_radius', 'progress_checker.movement_time_allowance']),
                   ('/planner_server', ['GridBased.tolerance', 'GridBased.allow_unknown']),
                   ('/local_costmap/local_costmap', ['robot_radius', 'footprint', 'inflation_layer.inflation_radius'])):
    for k in keys:
        r = subprocess.run(['ros2', 'param', 'get', node, k], capture_output=True, text=True, timeout=10)
        print(f'{node} {k}: {(r.stdout or r.stderr).strip()}')
import os; os._exit(0)
