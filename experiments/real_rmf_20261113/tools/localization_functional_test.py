#!/usr/bin/env python3
"""LAPTOP functional test of the map_002 localization configuration (AMCL on the SAVED map) with a SYNTHETIC robot: a kinematic robot drives
along the RMF graph on map_002, a ray-cast LiDAR (244 beams) of the SAVED map is published as /scan_slam, odometry has scale/yaw drift.
No real LIMO, no motors, ROS domain 153, localhost only. What it can show: the configuration works end to end (single /map authority at
1 Hz, content hash of /map == saved map, AMCL map->odom, convergence from a correct initial pose, the scan-consistency check separates a
correct from a wrong initial pose). What it CANNOT show: real LiDAR/odometry quality, real map error, AMCL tuning on the robot.

  source /opt/ros/humble/setup.bash && PYTHONNOUSERSITE=1 python3 tools/localization_functional_test.py"""
import json
import math
import os
import signal
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.environ.update(ROS_DOMAIN_ID='153', ROS_LOCALHOST_ONLY='1')
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, 'tools')); sys.path.insert(0, os.path.join(ROOT, 'localization'))
import numpy as np                                              # noqa: E402
import yaml                                                     # noqa: E402
import rclpy                                                    # noqa: E402
import tf2_ros                                                  # noqa: E402
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped   # noqa: E402
from nav_msgs.msg import OccupancyGrid                          # noqa: E402
from rclpy.node import Node                                     # noqa: E402
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy       # noqa: E402
from sensor_msgs.msg import LaserScan                           # noqa: E402
from limo_rmf_real import map_identity as mi                    # noqa: E402
import map_tools as mt                                          # noqa: E402
import scan_consistency as sc                                   # noqa: E402

MAP_YAML = os.environ.get('REAL_MAP_YAML', os.path.expanduser('~/.local/share/robot-sim-projects/limo_field_20261113/results/maps_run010/map_002.yaml'))
CFG = json.load(open(os.path.join(ROOT, 'config', 'fleet_real.json')))
RES = []
PROCS = []


def check(name, ok, detail=''):
    RES.append((name, bool(ok)))
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)


def spawn(cmd):
    p = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    PROCS.append(p); return p


def stop_all():
    for p in PROCS:
        try:
            os.killpg(p.pid, signal.SIGTERM)
        except Exception:
            pass
    time.sleep(1.5)
    for p in PROCS:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except Exception:
            pass
    PROCS.clear()


def graph_path(m):
    """waypoint polyline: start (0,0) -> wp nearest start -> BFS over lanes -> wp nearest (3.5, -0.2)"""
    pos = {w['name']: tuple(w['rmf']) for w in CFG['waypoints']}
    adj = {n: set() for n in pos}
    for a, b in CFG['lanes']:
        adj[a].add(b); adj[b].add(a)
    s = min(pos, key=lambda n: math.hypot(pos[n][0], pos[n][1]))
    g = min(pos, key=lambda n: math.hypot(pos[n][0] - 3.5, pos[n][1] + 0.2))
    prev, q = {s: None}, [s]
    while q:
        u = q.pop(0)
        for v in adj[u]:
            if v not in prev:
                prev[v] = u; q.append(v)
    path, u = [], g
    while u is not None:
        path.append(pos[u]); u = prev[u]
    return [(0.0, 0.0)] + path[::-1]


class Sim(Node):
    def __init__(self, canon, ymap, route, speed=0.25):
        super().__init__('synthetic_robot')
        self.canon, self.res, self.origin = canon, ymap['resolution'], ymap['origin'][:2]
        self.route, self.i = route, 1
        self.truth = [route[0][0], route[0][1], 0.0]; self.odom = [0.0, 0.0, 0.0]
        self.speed, self.rng = speed, np.random.default_rng(1)
        self.tfb = tf2_ros.TransformBroadcaster(self); self.stat = tf2_ros.StaticTransformBroadcaster(self)
        self.scan_pub = self.create_publisher(LaserScan, '/scan_slam', 10)
        t = TransformStamped(); t.header.frame_id = 'base_footprint'; t.child_frame_id = 'laser'; t.transform.rotation.w = 1.0
        t.header.stamp = self.get_clock().now().to_msg(); self.stat.sendTransform(t)
        self.last = time.monotonic(); self.done = False; self.scan_i = 0
        self.create_timer(0.05, self.step)

    def step(self):
        now = time.monotonic(); dt = min(now - self.last, 0.2); self.last = now
        v = w = 0.0
        if self.i < len(self.route) and not self.done:
            tx, ty = self.route[self.i]; dx, dy = tx - self.truth[0], ty - self.truth[1]
            d = math.hypot(dx, dy); err = (math.atan2(dy, dx) - self.truth[2] + math.pi) % (2 * math.pi) - math.pi
            if d < 0.05:
                self.i += 1
                if self.i >= len(self.route):
                    self.done = True
            elif abs(err) > 0.12:
                w = math.copysign(0.8, err)
            else:
                v = self.speed; w = 1.5 * err
        self.truth[2] += w * dt; self.truth[0] += v * dt * math.cos(self.truth[2]); self.truth[1] += v * dt * math.sin(self.truth[2])
        # odometry with 2 % scale error, small yaw-rate bias and noise
        self.odom[2] += (w * 1.02 + 0.004) * dt + self.rng.normal(0, 0.0005)
        self.odom[0] += v * 1.02 * dt * math.cos(self.odom[2]); self.odom[1] += v * 1.02 * dt * math.sin(self.odom[2])
        t = TransformStamped(); t.header.stamp = self.get_clock().now().to_msg(); t.header.frame_id = 'odom'; t.child_frame_id = 'base_footprint'
        t.transform.translation.x, t.transform.translation.y = self.odom[0], self.odom[1]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.odom[2] / 2), math.cos(self.odom[2] / 2)
        self.tfb.sendTransform(t)
        self.scan_i += 1
        if self.scan_i % 2 == 0:                                       # 10 Hz scans
            n = 244; inc = 2 * math.pi / n
            r = sc.raycast(self.canon, self.res, self.origin, tuple(self.truth), n=n, angle_min=-math.pi, angle_inc=inc, range_max=8.0, noise_std=0.01, rng=self.rng)
            m = LaserScan(); m.header.stamp = t.header.stamp; m.header.frame_id = 'laser'
            m.angle_min, m.angle_max, m.angle_increment, m.range_min, m.range_max = -math.pi, math.pi - inc, inc, 0.12, 8.0
            m.ranges = [float(x) if np.isfinite(x) else float('inf') for x in r]; self.scan_pub.publish(m)


class Probe(Node):
    def __init__(self):
        super().__init__('probe')
        self.map_msgs = []; self.tfb = tf2_ros.Buffer(); self.tfl = tf2_ros.TransformListener(self.tfb, self)
        self.create_subscription(OccupancyGrid, '/map', lambda m: self.map_msgs.append((time.monotonic(), m)), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))

    def pose(self):
        try:
            t = self.tfb.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            q = t.transform.rotation
            return t.transform.translation.x, t.transform.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        except Exception:
            return None


def amcl_params_file(x, y, yaw, path):
    p = yaml.safe_load(open(os.path.join(ROOT, 'localization', 'amcl_real_map002.yaml')))
    p['amcl']['ros__parameters']['initial_pose'] = {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw}
    yaml.safe_dump(p, open(path, 'w')); return path


def run_scenario(name, init, canon, ymap, route, dist, tmp, exp_pgm, exp_content):
    print(f'\n== scenario {name}: initial pose {init}', flush=True)
    rclpy.init()
    sim, probe = Sim(canon, ymap, route), Probe()
    ex = rclpy.executors.MultiThreadedExecutor(); ex.add_node(sim); ex.add_node(probe)
    spawn([sys.executable, '-u', os.path.join(ROOT, 'localization', 'static_map_publisher.py'), '--map-yaml', MAP_YAML,
           '--expect-pgm-sha256', exp_pgm, '--expect-content-sha256', exp_content])
    pf = amcl_params_file(*init, os.path.join(tmp, f'amcl_{name}.yaml'))
    spawn(['ros2', 'run', 'nav2_amcl', 'amcl', '--ros-args', '--params-file', pf])
    spawn(['ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args', '-r', '__node:=localization_manager', '-p', 'autostart:=true', '-p', 'node_names:=[amcl]'])
    out = {}
    t0 = time.monotonic(); tf_up = None
    scores, errs = [], []
    while time.monotonic() - t0 < 120 and not (sim.done and time.monotonic() - t0 > 5):
        ex.spin_once(timeout_sec=0.05)
        p = probe.pose()
        if p is not None and tf_up is None:
            tf_up = time.monotonic() - t0
        if p is not None and int((time.monotonic() - t0) * 2) % 2 == 0 and len(errs) < 100000:
            ts = sim.truth
            errs.append((math.hypot(p[0] - ts[0], p[1] - ts[1]), abs((p[2] - ts[2] + math.pi) % (2 * math.pi) - math.pi)))
            r = sc.score_scan(dist, ymap['resolution'], ymap['origin'][:2], p, sc.raycast(canon, ymap['resolution'], ymap['origin'][:2], tuple(ts), range_max=8.0), -math.pi, 2 * math.pi / 244)
            scores.append(r['score'])
    for _ in range(40):
        ex.spin_once(timeout_sec=0.05)
    p = probe.pose(); ts = sim.truth
    out.update(tf_up=tf_up, final_err=None if p is None else math.hypot(p[0] - ts[0], p[1] - ts[1]), final_yaw_err=None if p is None else abs((p[2] - ts[2] + math.pi) % (2 * math.pi) - math.pi),
               scores=scores, errs=errs, route_done=sim.done, maps=list(probe.map_msgs), pubs=probe.count_publishers('/map'))
    ex.shutdown(); sim.destroy_node(); probe.destroy_node(); rclpy.shutdown(); stop_all(); time.sleep(2)
    return out


def main():
    ymap = yaml.safe_load(open(MAP_YAML)); ymap['resolution'] = float(ymap['resolution'])
    pgm = os.path.join(os.path.dirname(MAP_YAML), ymap['image'])
    import hashlib
    pgm_sha = hashlib.sha256(open(pgm, 'rb').read()).hexdigest()
    sig, canon = mi.signature_from_pgm(pgm, 'map_002@run_010')
    m = mt.SavedMap(MAP_YAML); route = graph_path(m)
    dist = sc.occupied_distance_m(canon, ymap['resolution'])
    tmp = os.path.join(ROOT, 'out', 'loc_test_tmp'); os.makedirs(tmp, exist_ok=True)
    print(f'route: {len(route)} points, length {sum(math.hypot(route[i+1][0]-route[i][0], route[i+1][1]-route[i][1]) for i in range(len(route)-1)):.1f} m')
    try:
        print('\n== static checks')
        check('bad expected hash makes static_map_publisher refuse to start (no wrong map published)',
              subprocess.run([sys.executable, os.path.join(ROOT, 'localization', 'static_map_publisher.py'), '--map-yaml', MAP_YAML, '--expect-pgm-sha256', '0' * 64, '--expect-content-sha256', sig['content_sha256']], capture_output=True, text=True, timeout=30).returncode == 3)
        A = run_scenario('A_correct_initial_pose', (0.0, 0.0, 0.0), canon, ymap, route, dist, tmp, pgm_sha, sig['content_sha256'])
        maps = A['maps']
        check('exactly ONE publisher on /map', A['pubs'] == 1, f"{A['pubs']}")
        ts_ = [t for t, _ in maps]
        rate = (len(ts_) - 1) / (ts_[-1] - ts_[0]) if len(ts_) > 2 else 0
        check('/map republished at ~1 Hz (supervisor needs age <= 4 s)', 0.7 <= rate <= 1.4, f'{rate:.2f} Hz, {len(ts_)} messages')
        if maps:
            mm = maps[-1][1]; d = np.array(mm.data, np.int8).reshape(mm.info.height, mm.info.width)[::-1, :]
            rc = np.full(d.shape, 128, np.uint8); rc[d == 0] = 255; rc[d == 100] = 0
            check('content hash of the PUBLISHED /map == saved map_002 identity', mi.content_sha256(rc) == sig['content_sha256'], mi.content_sha256(rc)[:12])
        check('AMCL provides map->odom (TF map->base_footprint resolvable)', A['tf_up'] is not None, f"after {A['tf_up']:.1f} s" if A['tf_up'] else '')
        check('synthetic robot completed the route', A['route_done'])
        e = np.array([x[0] for x in A['errs']]) if A['errs'] else np.array([9.9])
        check('AMCL position error stays < 0.35 m along the route (correct initial pose)', float(e.max()) < 0.35, f'max {e.max():.2f} m, mean {e.mean():.2f} m, final {A["final_err"]:.2f} m, yaw err {A["final_yaw_err"]:.2f} rad')
        sa = np.array(A['scores']) if A['scores'] else np.array([0.0])
        check('scan-consistency verdict is GOOD (score >= %.2f) for the correct pose' % sc.GOOD_SCORE, float(np.median(sa)) >= sc.GOOD_SCORE, f'median {np.median(sa):.2f}, min {sa.min():.2f}')
        B = run_scenario('B_wrong_initial_pose', (1.5, -0.5, math.pi / 2), canon, ymap, route, dist, tmp, pgm_sha, sig['content_sha256'])
        sb = np.array(B['scores']) if B['scores'] else np.array([0.0]); eb = np.array([x[0] for x in B['errs']]) if B['errs'] else np.array([9.9])
        check('WRONG initial pose really gives a wrong localization in this test (error > 0.5 m)', float(np.median(eb)) > 0.5, f'median error {np.median(eb):.2f} m')
        check('scan-consistency check DETECTS it (median score below the GOOD threshold)', float(np.median(sb)) < sc.GOOD_SCORE, f'median score {np.median(sb):.2f} vs correct {np.median(sa):.2f}')
        print(f'\nINFO score separation: correct median {np.median(sa):.2f} (min {sa.min():.2f}); wrong median {np.median(sb):.2f} (max {sb.max():.2f})')
    finally:
        stop_all()
        bad = [n for n, ok in RES if not ok]
        print(f'\nRESULT: {len(RES) - len(bad)}/{len(RES)} checks passed' + (f'; FAILED: {bad}' if bad else ''), flush=True)
    return 0 if not bad else 1


if __name__ == '__main__':
    rc = main(); sys.stdout.flush(); os._exit(rc)
