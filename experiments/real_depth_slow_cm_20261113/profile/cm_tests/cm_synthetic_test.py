#!/usr/bin/env python3
"""Runtime test of the REAL nav2_collision_monitor node (bundle parameters) against a SYNTHETIC kinematic LIMO. No Gazebo, no hardware, no Nav2 planner.
Synthetic: kinematic robot (instant velocity, Gate watchdog 0.25 s emulated), ray-cast LiDAR (244 beams, range_min 0.12, latency 0.15 s), Depth cloud
(HFOV 66 deg, valid 0.447..3 m, latency 0.56 s), optional obstacle memory (stand-in for local-costmap lethal cells). Domain 154, localhost only.
Configs: A = approach + stop + slow ring | B = approach + stop only | C = B + REAL obstacle_memory_node (subscribes the synthetic LiDAR/Depth streams).
--gate also runs the REAL stall_detector_node (Safety Gate) between the monitor and the simulated motors.
  source /opt/ros/humble/setup.bash; source <capstone underlay>; source <bundle overlay>; PYTHONNOUSERSITE=1 python3 tests/cm_synthetic_test.py --cfg A --v 0.15 --ttc 1.0"""
import argparse, json, math, os, signal, subprocess, sys, time
os.environ.update(ROS_DOMAIN_ID='154', ROS_LOCALHOST_ONLY='1')
import numpy as np, yaml, rclpy
import tf2_ros
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from ament_index_python.packages import get_package_prefix
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CM_BIN = '/opt/ros/humble/lib/nav2_collision_monitor/collision_monitor'; LM_BIN = '/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager'
BODY = (-0.163, 0.161, -0.11, 0.11)      # real body: mesh x range, overall width; the tablet is NOT modelled
CAM_X, CAM_HFOV, CAM_MIN, CAM_MAX, LASER_X = 0.084, math.radians(66), 0.447, 3.0, 0.103

def circ(x, y, r=0.0125, scan=True, depth=True, **kw): return dict(kind='c', x=x, y=y, r=r, scan=scan, depth=depth, **kw)
def seg(x0, y0, x1, y1, scan=True, depth=True): return dict(kind='s', p=(x0, y0), q=(x1, y1), scan=scan, depth=depth)

def alive(o, wt): return o.get('life') is None or o['life'][0] <= wt <= o['life'][1]

def surface_points(o, step=0.02):
    if o['kind'] == 'c':
        n = max(8, int(2 * math.pi * o['r'] / step)); return [(o['x'] + o['r'] * math.cos(a), o['y'] + o['r'] * math.sin(a)) for a in np.linspace(0, 2 * math.pi, n, endpoint=False)]
    (x0, y0), (x1, y1) = o['p'], o['q']; n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step)); return [(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t) for t in np.linspace(0, 1, n)]

def gap_to_body(pose, obstacles, surf):
    x, y, yaw = pose; c, s = math.cos(yaw), math.sin(yaw)
    edge = [(bx, by) for bx in np.linspace(BODY[0], BODY[1], 24) for by in (BODY[2], BODY[3])] + [(bx, by) for by in np.linspace(BODY[2], BODY[3], 12) for bx in (BODY[0], BODY[1])]
    P = np.array([(x + bx * c - by * s, y + bx * s + by * c) for bx, by in edge]); best = 9.9
    for k, o in enumerate(obstacles):
        S = surf[k]; best = min(best, float(np.min(np.hypot(P[:, None, 0] - S[None, :, 0], P[:, None, 1] - S[None, :, 1]))))
        if o['kind'] == 'c':
            lx, ly = (o['x'] - x) * c + (o['y'] - y) * s, -(o['x'] - x) * s + (o['y'] - y) * c
            if BODY[0] <= lx <= BODY[1] and BODY[2] <= ly <= BODY[3]: best = min(best, -0.01)   # centre inside the body = overrun
    return best

class Sim(Node):
    def __init__(s, scen, lat_scan, lat_depth):
        super().__init__('synthetic_limo')
        s.sc, s.lat_scan, s.lat_depth = scen, lat_scan, lat_depth; s.last_step = time.monotonic(); s.surf = [np.array(surface_points(o)) for o in scen['obstacles']]
        s.pose = list(scen['pose']); s.hist = []; s.cmd = (0.0, 0.0); s.cmd_t = 0.0; s.t0 = time.monotonic(); s.out_log = []; s.mingap = 9.9; s.raw_msgs = 0; s.n_send = s.n_step = 0
        s.tfb = tf2_ros.TransformBroadcaster(s); s.stat = tf2_ros.StaticTransformBroadcaster(s)
        s.scan_pub = s.create_publisher(LaserScan, '/scan_slam', qos_profile_sensor_data); s.cloud_pub = s.create_publisher(PointCloud2, '/depth_obstacles/points', qos_profile_sensor_data)
        s.marks = set(); s.cm_on = scen.get('costmap', False); s.gate = scen.get('gate', False)
        s.cm_pub = s.create_publisher(OccupancyGrid, '/local_costmap/costmap', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        s.odom_pub = s.create_publisher(Odometry, '/odom', 10); s.scan_pub2 = s.create_publisher(LaserScan, '/scan', qos_profile_sensor_data); s.vel = (0.0, 0.0)
        if s.gate: s.create_subscription(Twist, '/cmd_vel', s.on_raw, 10)
        s.pre = s.create_publisher(Twist, '/cmd_vel_pre_cm', 10)
        if not s.gate: s.create_subscription(Twist, '/cmd_vel_raw', s.on_raw, 10)
        s.create_timer(0.02, s.step); s.create_timer(0.05, s.send_cmd); s.i = 0
    def t(s): return time.monotonic() - s.t0
    def on_raw(s, m): s.cmd = (m.linear.x, m.angular.z); s.cmd_t = time.monotonic(); s.raw_msgs += 1; s.out_log.append((s.t(), m.linear.x, m.angular.z))
    def send_cmd(s):
        s.n_send += 1; t = s.t()
        if t >= s.sc['warmup'] and s.sc.get('input_cut', lambda t: False)(t - s.sc['warmup']): return
        v, w = s.sc['profile'](t - s.sc['warmup']) if t >= s.sc['warmup'] else (0.0, 0.0)
        m = Twist(); m.linear.x, m.angular.z = float(v), float(w); s.pre.publish(m)
    def pose_at(s, tt):
        for t_, p in reversed(s.hist):
            if t_ <= tt: return p
        return s.hist[0][1] if s.hist else tuple(s.pose)
    def step(s):
        s.n_step += 1; now = time.monotonic(); dt = min(now - s.last_step, 0.1); s.last_step = now
        v, w = s.cmd if now - s.cmd_t < 0.25 else (0.0, 0.0)      # Gate watchdog emulation: no /cmd_vel_raw for 0.25 s => zero
        x, y, yaw = s.pose; yaw += w * dt; x += v * dt * math.cos(yaw); y += v * dt * math.sin(yaw); s.pose = [x, y, yaw]; s.hist.append((s.t(), tuple(s.pose))); s.hist = s.hist[-400:]
        tf = TransformStamped(); tf.header.stamp = s.get_clock().now().to_msg(); tf.header.frame_id = 'odom'; tf.child_frame_id = 'base_footprint'
        tf.transform.translation.x, tf.transform.translation.y = x, y; tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2); s.tfb.sendTransform(tf)
        for child, xoff in ((() if s.sc.get('tf_cut', lambda t: False)(s.t() - s.sc['warmup']) else (('laser_link', LASER_X), ('camera_depth', CAM_X)))):      # sensor frames as regular TF (static-TF delivery to an already running monitor was flaky)
            t2 = TransformStamped(); t2.header.stamp = tf.header.stamp; t2.header.frame_id = 'base_footprint'; t2.child_frame_id = child; t2.transform.translation.x = xoff; t2.transform.rotation.w = 1.0; s.tfb.sendTransform(t2)
        wt = s.t() - s.sc['warmup']; s.vel = (v, w)
        od = Odometry(); od.header.stamp = tf.header.stamp; od.header.frame_id = 'odom'; od.child_frame_id = 'base_footprint'; od.pose.pose.position.x, od.pose.pose.position.y = x, y
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2); od.twist.twist.linear.x = float(v); od.twist.twist.angular.z = float(w); s.odom_pub.publish(od)
        if s.cm_on and s.n_step % 25 == 0: s.pub_costmap()
        for k, o in enumerate(s.sc['obstacles']):
            if 'vel' in o and wt > 0: o['x'] += o['vel'][0] * dt; o['y'] += o['vel'][1] * dt; s.surf[k] = np.array(surface_points(o))
        if wt > 0 and s.n_step % 3 == 0:
            act = [k for k, o in enumerate(s.sc['obstacles']) if alive(o, wt)]
            if act: s.mingap = min(s.mingap, gap_to_body(s.pose, [s.sc['obstacles'][k] for k in act], [s.surf[k] for k in act]))
        if s.n_step % 5 == 0 and not s.sc.get('scan_cut', lambda t: False)(wt): s.pub_scan()
        if s.n_step % 17 == 0 and not s.sc.get('depth_cut', lambda t: False)(wt): s.pub_cloud()
    def stamp(s, lat):
        n = s.get_clock().now().nanoseconds - int(lat * 1e9); h = Header(); h.stamp.sec, h.stamp.nanosec = n // 10 ** 9, n % 10 ** 9; return h
    def pub_scan(s):
        pose = s.pose_at(s.t() - s.lat_scan); lx = pose[0] + LASER_X * math.cos(pose[2]); ly = pose[1] + LASER_X * math.sin(pose[2]); n = 244; inc = 2 * math.pi / n
        ang = pose[2] - math.pi + np.arange(n) * inc; dx, dy = np.cos(ang), np.sin(ang); best = np.full(n, np.inf)
        wt = s.t() - s.sc['warmup']
        for o in s.sc['obstacles']:
            if not o['scan'] or not alive(o, wt): continue
            if o['kind'] == 'c':
                fx, fy = lx - o['x'], ly - o['y']; b = fx * dx + fy * dy; c = fx * fx + fy * fy - o['r'] ** 2; d = b * b - c
                with np.errstate(invalid='ignore'): t = -b - np.sqrt(d)
                t = np.where((d >= 0) & (t > 0), t, np.inf)
            else:
                (x0, y0), (x1, y1) = o['p'], o['q']; ex, ey = x1 - x0, y1 - y0; den = dx * ey - dy * ex
                with np.errstate(divide='ignore', invalid='ignore'): t = ((x0 - lx) * ey - (y0 - ly) * ex) / den; u = ((x0 - lx) * dy - (y0 - ly) * dx) / den
                t = np.where((np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1), t, np.inf)
            best = np.minimum(best, t)
        r = np.where((best >= 0.12) & (best <= 8.0), best, np.inf)
        if s.cm_on: s.costmap_update(lx, ly, dx, dy, r, 0.12, 4.0)
        m = LaserScan(); m.header = s.stamp(s.lat_scan); m.header.frame_id = 'laser_link'; m.angle_min, m.angle_max, m.angle_increment, m.range_min, m.range_max = -math.pi, math.pi - inc, inc, 0.12, 8.0; m.ranges = [float(x) for x in r]; s.scan_pub.publish(m); s.scan_pub2.publish(m)
    def costmap_update(s, ox, oy, dx, dy, r, rmin, rclear):
        """Nav2 ObstacleLayer emulation: mark the hit cell, clear cells along each ray (rays only clear beyond rmin from the sensor origin)."""
        res = 0.05; step = res * 0.5
        for k in range(len(dx)):
            hit = np.isfinite(r[k]); L = float(r[k]) if hit else rclear
            if L > rclear: L = rclear; hit = False
            ts = np.arange(rmin, max(L - res, rmin), step)
            if ts.size:
                for c in set(zip(np.round((ox + ts * dx[k]) / res).astype(int).tolist(), np.round((oy + ts * dy[k]) / res).astype(int).tolist())): s.marks.discard(c)
            if hit: s.marks.add((int(round((ox + L * dx[k]) / res)), int(round((oy + L * dy[k]) / res))))
    def pub_costmap(s):
        res = 0.05; n = 80; x, y, _ = s.pose; i0, j0 = round(x / res) - n // 2, round(y / res) - n // 2
        g = np.zeros((n, n), np.int8)
        for (ci, cj) in s.marks:
            if 0 <= ci - i0 < n and 0 <= cj - j0 < n: g[cj - j0, ci - i0] = 100
        m = OccupancyGrid(); m.header.stamp = s.get_clock().now().to_msg(); m.header.frame_id = 'odom'; m.info.resolution = res; m.info.width = m.info.height = n
        m.info.origin.position.x, m.info.origin.position.y = (i0 - 0.5) * res, (j0 - 0.5) * res; m.info.origin.orientation.w = 1.0; m.data = g.flatten().tolist(); s.cm_pub.publish(m)
    def pub_cloud(s):
        pose = s.pose_at(s.t() - s.lat_depth); x, y, yaw = pose; c, sn = math.cos(yaw), math.sin(yaw); cx, cy = x + CAM_X * c, y + CAM_X * sn; pts = []
        wt = s.t() - s.sc['warmup']
        for o in s.sc['obstacles']:
            if not o['depth'] or not alive(o, wt): continue
            for px, py in surface_points(o):
                dx, dy = px - cx, py - cy; r = math.hypot(dx, dy); ang = (math.atan2(dy, dx) - yaw + math.pi) % (2 * math.pi) - math.pi
                if CAM_MIN <= r <= CAM_MAX and abs(ang) <= CAM_HFOV / 2:
                    if s.cm_on: s.marks.add((round(px / 0.05), round(py / 0.05)))
                    pts.append(((px - x) * c + (py - y) * sn, -(px - x) * sn + (py - y) * c, 0.10))
        h = s.stamp(s.lat_depth); h.frame_id = 'base_footprint'; s.cloud_pub.publish(point_cloud2.create_cloud_xyz32(h, pts if pts else [(100.0, 100.0, 5.0)]))

def run(name, scen, ttc, depth_on=True, duration=12.0, cfg='A', src_timeout=None):
    p = yaml.safe_load(open(os.path.join(ROOT, 'src/limo_capstone/config/collision_monitor_limo.yaml')))['collision_monitor']['ros__parameters']
    p['FootprintApproach']['time_before_collision'] = ttc; p['observation_sources'] = ['scan'] + (['depth'] if depth_on else [])
    if cfg == 'A': p['polygons'] = ['FootprintApproach', 'StopZone', 'SlowZone']
    else: p['polygons'] = ['FootprintApproach', 'StopZone']
    if cfg == 'C': p['observation_sources'] = p['observation_sources'] + ['memory']
    if src_timeout: p['source_timeout'] = src_timeout
    pf = f'/tmp/cm_test_{os.getpid()}.yaml'; yaml.safe_dump({'collision_monitor': {'ros__parameters': p}}, open(pf, 'w')); procs = []
    def spawn(cmd, tag):
        lg = open(f'/tmp/cm_{name}_{tag}.log', 'w') if os.environ.get('CM_LOG') else subprocess.DEVNULL
        procs.append(subprocess.Popen(cmd, stdout=lg, stderr=lg, start_new_session=True))
    if not scen.get('no_monitor'):
        spawn([CM_BIN, '--ros-args', '--params-file', pf], 'cm')
        spawn([LM_BIN, '--ros-args', '-p', 'autostart:=true', '-p', 'node_names:=[collision_monitor]', '-p', 'bond_timeout:=4.0'], 'lm')
    if cfg == 'C': spawn([os.path.join(get_package_prefix('limo_capstone'), 'lib/limo_capstone/obstacle_memory_node')], 'mem')
    if scen.get('gate'):
        scen['gate_proc'] = True
        spawn([os.path.join(get_package_prefix('limo_capstone'), 'lib/limo_capstone/stall_detector_node'), '--ros-args', '-p', 'enabled:=true', '-p', 'enable_auto_reverse:=false',
               '-p', 'depth_mode:=disabled', '-p', 'require_lidar_odom:=false', '-p', 'sensor_timeout_sec:=0.38', '-p', 'estimator_odom_topic:=/odom'], 'gate')
    WARM = 7.0; scen['warmup'] = WARM; killed = False; cut_t = scen.get('monitor_kill_at')
    rclpy.init(); sim = Sim(scen, scen.get('lat_scan', 0.15), scen.get('lat_depth', 0.56)); ex = rclpy.executors.SingleThreadedExecutor(); ex.add_node(sim)
    while sim.t() < WARM + duration:
        ex.spin_once(timeout_sec=0.01)
        if cut_t is not None and not killed and sim.t() >= WARM + cut_t:
            for pr in procs[:2]: os.killpg(pr.pid, signal.SIGKILL)
            killed = True
    out = [(t - WARM, v, w) for t, v, w in sim.out_log if t > WARM]
    res = dict(name=name, cfg=cfg, mingap_m=round(sim.mingap, 3), final_pose=[round(x, 3) for x in sim.pose], raw_msgs=sim.raw_msgs, n_send=sim.n_send, n_step=sim.n_step, out=out)
    sim.destroy_node(); ex.shutdown(); rclpy.shutdown()
    for pr in procs:
        try: os.killpg(pr.pid, signal.SIGKILL)
        except Exception: pass
    time.sleep(1.5); os.unlink(pf); return res

def fwd(v): return lambda t: (v, 0.0)
def rot(w): return lambda t: (0.0, w)
def build(V):
    D = 1.5 if abs(V) <= 0.2 else 3.0
    return {
 'open_space': dict(pose=(0, 0, 0), obstacles=[], profile=fwd(V), duration=10),
 'corridor_0p80_passable': dict(pose=(0, 0, 0), obstacles=[seg(-1, 0.40, 8, 0.40), seg(-1, -0.40, 8, -0.40)], profile=fwd(V), duration=10),
 'corridor_0p26_tight_passable': dict(pose=(0, 0, 0), obstacles=[seg(-1, 0.13, 8, 0.13), seg(-1, -0.13, 8, -0.13)], profile=fwd(V), duration=10),
 'corridor_0p18_narrower_than_body': dict(pose=(0, 0, 0), obstacles=[seg(0.8, 0.09, 8, 0.09), seg(0.8, -0.09, 8, -0.09)], profile=fwd(V), duration=10),
 'one_side_wall_y+0.30': dict(pose=(0, 0, 0), obstacles=[seg(-1, 0.30, 8, 0.30)], profile=fwd(V), duration=10),
 'static_wall_0p30': dict(pose=(0, 0, 0), obstacles=[seg(0.30, -0.5, 0.30, 0.5)], profile=fwd(V), duration=5),
 'static_pole_0p30': dict(pose=(0, 0, 0), obstacles=[circ(0.30, 0.0)], profile=fwd(V), duration=5),
 'front_wall': dict(pose=(0, 0, 0), obstacles=[seg(D, -1.5, D, 1.5)], profile=fwd(V), duration=14),
 'front_pole_scan': dict(pose=(0, 0, 0), obstacles=[circ(D, 0.0)], profile=fwd(V), duration=14),
 'moving_pole_crossing': dict(pose=(0, 0, 0), obstacles=[circ(D - 0.3, -1.2, 0.05, vel=(0.0, 0.30))], profile=fwd(V), duration=14),
 'reverse_pole_behind': dict(pose=(0, 0, 0), obstacles=[circ(-1.5, 0.0)], profile=fwd(-V), duration=12),
 'rotate_pole_in_sweep': dict(pose=(0, 0, 0), obstacles=[circ(0.02, 0.19)], profile=rot(0.5), duration=8),
 'rotate_free_pole_0p45': dict(pose=(0, 0, 0), obstacles=[circ(0.45, 0.0)], profile=rot(0.5), duration=8),
 'depth_only_low_obstacle': dict(pose=(0, 0, 0), obstacles=[circ(D, 0.0, scan=False)], profile=fwd(V), duration=14),
 'ghost_pole_removed_in_view': dict(pose=(0, 0, 0), obstacles=[circ(0.75, 0.0, life=(0, 2.5))], profile=fwd(V), duration=14),
 'ghost_pole_removed_in_blind_zone': dict(pose=(0, 0, 0), obstacles=[circ(0.30, 0.0, life=(0, 6.0))], profile=fwd(V), duration=10),
 'sensor_tf_lost': dict(pose=(0, 0, 0), obstacles=[circ(1.5, 0.0)], profile=fwd(V), tf_cut=lambda t: t > 1.0, duration=14),
 'scan_goes_stale': dict(pose=(0, 0, 0), obstacles=[], profile=fwd(V), scan_cut=lambda t: t > 3.0, duration=8),
 'depth_goes_stale': dict(pose=(0, 0, 0), obstacles=[], profile=fwd(V), depth_cut=lambda t: t > 3.0, duration=8),
 'input_lost': dict(pose=(0, 0, 0), obstacles=[], profile=fwd(V), input_cut=lambda t: t > 3.0, duration=8),
 'monitor_killed': dict(pose=(0, 0, 0), obstacles=[], profile=fwd(V), monitor_kill_at=3.0, duration=8),
    }

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--ttc', type=float, default=1.0); ap.add_argument('--v', type=float, default=0.15); ap.add_argument('--cfg', default='A'); ap.add_argument('--no-depth', action='store_true'); ap.add_argument('--gate', action='store_true')
    ap.add_argument('--lat-depth', type=float); ap.add_argument('--src-timeout', type=float); ap.add_argument('--only'); ap.add_argument('--json'); a = ap.parse_args(); rows = []
    for name, sc in build(a.v).items():
        if a.only and a.only != name: continue
        sc = dict(sc); sc['gate'] = a.gate
        if a.lat_depth: sc['lat_depth'] = a.lat_depth
        r = run(name, sc, a.ttc, depth_on=not a.no_depth, duration=sc.get('duration', 12.0), cfg=a.cfg, src_timeout=a.src_timeout); out = r['out']
        cmdv = 0.5 if 'rotate' in name else abs(a.v); mv = [abs(w) if 'rotate' in name else abs(v) for _, v, w in out]
        r['mean_out_over_cmd'] = round(float(np.mean(mv)) / cmdv, 2) if mv else 0.0; r['collision'] = bool(r['mingap_m'] <= 0.0)
        last = out[-1] if out else None; r['stopped_at_end'] = bool((last is None) or (abs(last[1]) < 1e-3 and abs(last[2]) < 1e-3) or name in ('input_lost', 'monitor_killed'))
        print(f"{name:34s} cfg{a.cfg} v{a.v:.2f} min_gap {r['mingap_m']:+.3f}  coll {str(r['collision']):5s}  out/cmd {r['mean_out_over_cmd']:.2f}  stopped {r['stopped_at_end']}  msgs {r['raw_msgs']}  final {r['final_pose'][:2]}", flush=True); rows.append(r)
    if a.json: json.dump(rows, open(a.json, 'w'), default=lambda o: o.item() if hasattr(o, 'item') else str(o))
if __name__ == '__main__': main()
