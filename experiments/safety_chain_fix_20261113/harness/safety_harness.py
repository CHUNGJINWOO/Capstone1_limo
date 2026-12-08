#!/usr/bin/env python3
"""Safety-chain regression harness (laptop only; no Gazebo, no hardware, no Nav2 planner).

What is REAL here (unmodified binaries / node scripts started as separate processes):
  nav2_collision_monitor 1.1.x + lifecycle manager, obstacle_memory_node, stall_detector_node (Safety Gate),
  limo_depth_obstacles depth filter.  `--variant baseline|fixed` selects which node scripts are started.
What is SYNTHETIC (this file): a kinematic LIMO with an assumed actuation model, ray-cast LiDAR, a Depth cloud, an emulation of
  F4 (lidar odometry) + odom_tf_relay, and a fake Nav2 (command publisher + NavigateToPose action status).

Differences to the original cm_synthetic_test.py (kept verbatim in ../baseline):
  * Depth is published as /camera/depth/points in `camera_color_optical_frame` through the real TF chain
    odom -> base_footprint -> base_link -> camera_link(x, z, pitch) -> camera_color_optical_frame, and goes through the REAL depth filter.
  * odom -> base_footprint is published like the real F4 relay: 10 Hz, stamped with the scan stamp (so it lags the sensors).
  * The real Gate is always in the loop; the robot is driven by the Gate's final /cmd_vel only.
  * PASS/FAIL comes from measured topics and the simulated robot state. No verdict depends on the scenario name.
  * Every scenario is recorded (rosbag + JSONL event log + parameters) under runs/<run_id>/<variant>/<scenario>/.

ASSUMED (not measured on the robot, see README): actuation delay 0.10 s, deceleration 1.0 m/s^2, MCU command timeout 0.40 s,
LiDAR latency 0.15 s, Depth stamp latency 0.30 s, body rectangle from the mesh (tablet NOT modelled).
"""
import argparse, hashlib, json, math, os, signal, subprocess, sys, time, uuid

DOMAIN = os.environ.get('SAFETY_HARNESS_DOMAIN', '181')
os.environ.update(ROS_DOMAIN_ID=DOMAIN, ROS_LOCALHOST_ONLY='1', PYTHONDONTWRITEBYTECODE='1', PYTHONNOUSERSITE='1')
import numpy as np, yaml, rclpy
import tf2_ros
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist, TransformStamped, PolygonStamped, Point32
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32MultiArray, Header, String

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CM_BIN = '/opt/ros/humble/lib/nav2_collision_monitor/collision_monitor'
LM_BIN = '/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager'
BODY = (-0.163, 0.161, -0.11, 0.11)            # mesh x range, overall width; tablet NOT modelled
LASER_X = 0.103
CAM_X, CAM_Z, CAM_PITCH = 0.084, 0.192, 0.104  # values used in the field run (camera_z / camera_pitch arguments)
CAM_HFOV, CAM_VFOV, CAM_MIN, CAM_MAX = math.radians(66.0), math.radians(45.0), 0.447, 3.0
ACT_DELAY, ACT_DECEL, ACT_ANG_ACC, MCU_TIMEOUT = 0.10, 1.0, 3.0, 0.40   # ASSUMED actuation model
WARM = 8.0
OPT = 'camera_color_optical_frame'


def q_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def rot(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


Q_CAM = q_rpy(0.0, CAM_PITCH, 0.0)                         # base_link -> camera_link
Q_OPT = q_rpy(-math.pi / 2, 0.0, -math.pi / 2)             # camera_link -> optical (REP 103)
R_BASE_OPT = rot(Q_CAM) @ rot(Q_OPT)                       # base <- optical
T_BASE_OPT = np.array([CAM_X, 0.0, CAM_Z])


def circ(x, y, r=0.0125, scan=True, depth=True, **kw): return dict(kind='c', x=x, y=y, r=r, scan=scan, depth=depth, **kw)
def seg(x0, y0, x1, y1, scan=True, depth=True, **kw): return dict(kind='s', p=(x0, y0), q=(x1, y1), scan=scan, depth=depth, **kw)
def room(): return [seg(-3, -3, 7, -3, depth=False, env=True), seg(7, -3, 7, 3, depth=False, env=True), seg(7, 3, -3, 3, depth=False, env=True), seg(-3, 3, -3, -3, depth=False, env=True)]
def alive(o, wt): return o.get('life') is None or o['life'][0] <= wt <= o['life'][1]


def surface_points(o, step=0.02):
    if o['kind'] == 'c':
        n = max(8, int(2 * math.pi * o['r'] / step))
        return [(o['x'] + o['r'] * math.cos(a), o['y'] + o['r'] * math.sin(a)) for a in np.linspace(0, 2 * math.pi, n, endpoint=False)]
    (x0, y0), (x1, y1) = o['p'], o['q']; n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step))
    return [(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t) for t in np.linspace(0, 1, n)]


def gap_to_body(pose, obstacles, surf):
    x, y, yaw = pose; c, s = math.cos(yaw), math.sin(yaw)
    edge = [(bx, by) for bx in np.linspace(BODY[0], BODY[1], 24) for by in (BODY[2], BODY[3])] + [(bx, by) for by in np.linspace(BODY[2], BODY[3], 12) for bx in (BODY[0], BODY[1])]
    P = np.array([(x + bx * c - by * s, y + bx * s + by * c) for bx, by in edge]); best = 9.9
    for k, o in enumerate(obstacles):
        S = surf[k]; best = min(best, float(np.min(np.hypot(P[:, None, 0] - S[None, :, 0], P[:, None, 1] - S[None, :, 1]))))
        pts = [(o['x'], o['y'])] if o['kind'] == 'c' else S.tolist()
        for px, py in pts:
            lx, ly = (px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c
            if BODY[0] <= lx <= BODY[1] and BODY[2] <= ly <= BODY[3]: best = min(best, -0.01)     # obstacle inside the body = overrun
    return best


class Sim(Node):
    """Synthetic robot + sensors + fake Nav2. All measurements are appended to self.ev (written to events.jsonl)."""

    def __init__(s, sc):
        super().__init__('safety_harness_sim')
        s.sc = sc; s.t0 = time.monotonic(); s.ev = []
        s.obst = [dict(o) for o in sc['obstacles']]; s.surf = [np.array(surface_points(o)) for o in s.obst]
        s.pose = list(sc.get('pose', (0.0, 0.0, 0.0))); s.vel = [0.0, 0.0]; s.hist = []; s.cmdq = []; s.last_cmd_t = None; s.last_step = time.monotonic()
        s.mingap = 9.9; s.n = 0; s.frozen = {}; s.last_relay_stamp = -1; s.goal_id = uuid.uuid4().bytes
        s.lat_scan, s.lat_depth = sc.get('lat_scan', 0.15), sc.get('lat_depth', 0.30)
        s.tfb = tf2_ros.TransformBroadcaster(s)
        P = s.create_publisher
        s.p_scan = P(LaserScan, '/scan', qos_profile_sensor_data); s.p_slam = P(LaserScan, '/scan_slam', qos_profile_sensor_data)
        s.p_cloud = P(PointCloud2, '/camera/depth/points', qos_profile_sensor_data)
        s.p_odom = P(Odometry, '/odom', 20); s.p_lo = P(Odometry, '/odometry/lidar_odom', 20); s.p_on = P(Odometry, '/odom_nav2', 20)
        s.p_f4 = P(Float32MultiArray, '/diagnostics/f4_latency', 20); s.p_pre = P(Twist, '/cmd_vel_pre_cm', 10)
        s.p_goal = P(GoalStatusArray, '/navigate_to_pose/_action/status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        S = s.create_subscription
        S(Twist, '/cmd_vel', s.on_final, 10); S(Twist, '/cmd_vel_raw', lambda m: s.log('cm_out', v=m.linear.x, w=m.angular.z), 10)
        S(String, '/stall_detector/status_json', s.on_gate, 10); S(String, '/collision_monitor/memory_status', lambda m: s.log('mem_status', raw=m.data), 10)
        S(String, '/auto_mapping/depth_status', s.on_depth_status, 10)
        S(PointCloud2, '/collision_monitor/memory_points', s.on_mem, qos_profile_sensor_data)
        S(PointCloud2, '/depth_obstacles/points', lambda m: s.log('depth_obs', frame=m.header.frame_id, n=m.width * m.height), 10)
        s.gate_state = None; s.depth_code = None; s.mem = None
        s.p_fp = P(PolygonStamped, '/local_costmap/published_footprint', 10)      # what Nav2's local costmap publishes; the Humble monitor takes the APPROACH footprint only from here
        if s.sc.get('footprint', True): s.create_timer(0.2, s.pub_footprint)
        s.create_timer(0.02, s.step); s.create_timer(0.05, s.send_cmd); s.create_timer(0.2, s.pub_goal)

    # ---- helpers
    def t(s): return time.monotonic() - s.t0
    def wt(s): return s.t() - WARM
    def log(s, kind, **kw): s.ev.append(dict(t=round(s.wt(), 4), k=kind, **kw))
    def flag(s, name, default=None):
        f = s.sc.get(name); return default if f is None else f(s.wt())
    def stamp(s, lat):
        n = s.get_clock().now().nanoseconds - int(lat * 1e9); h = Header(); h.stamp.sec, h.stamp.nanosec = n // 10 ** 9, n % 10 ** 9; return h
    def pose_at(s, tt):
        for t_, p in reversed(s.hist):
            if t_ <= tt: return p
        return s.hist[0][1] if s.hist else tuple(s.pose)

    # ---- measured inputs
    def on_final(s, m):
        s.cmdq.append((time.monotonic(), m.linear.x, m.angular.z)); s.cmdq = s.cmdq[-200:]; s.last_cmd_t = time.monotonic(); s.log('gate_out', v=m.linear.x, w=m.angular.z)
    def on_gate(s, m):
        try: d = json.loads(m.data)
        except Exception: return
        st = d.get('state')
        if st != s.gate_state: s.gate_state = st; s.log('gate_state', state=st, reasons=d.get('fault_reasons'), latched=d.get('fault_latched'))
    def on_depth_status(s, m):
        try: c = json.loads(m.data).get('code')
        except Exception: return
        if c != s.depth_code: s.depth_code = c; s.log('depth_code', code=c)
    def on_mem(s, m):
        pts = [(float(p[0]), float(p[1])) for p in point_cloud2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)]
        s.mem = (s.wt(), m.header.frame_id, pts)
        if s.n % 10 == 0: s.log('mem_points', frame=m.header.frame_id, n=len(pts))

    # ---- fake Nav2
    def pub_footprint(s):
        """Nav2 costmap behaviour: circle of robot_radius (+ footprint_padding 0.01), 16 points, in the costmap global frame (odom) at the latest TF pose, stamped now"""
        r = s.sc.get('robot_radius', 0.22) + 0.01; x, y, _ = s.pose_at(s.t() - s.lat_scan); m = PolygonStamped(); m.header = s.stamp(0.0); m.header.frame_id = 'odom'
        m.polygon.points = [Point32(x=float(x + r * math.cos(a)), y=float(y + r * math.sin(a)), z=0.0) for a in np.linspace(0, 2 * math.pi, 16, endpoint=False)]; s.p_fp.publish(m)

    def send_cmd(s):
        if s.wt() < 0: return                                     # like an idle Nav2: nothing is published before a goal exists
        c = s.sc['profile'](s.wt())
        if c is None: return                                      # controller silent
        v, w = c
        jit = s.flag('cmd_gap')                                   # optional output jitter: skip publishing
        if jit: return
        m = Twist(); m.linear.x, m.angular.z = float(v), float(w); s.p_pre.publish(m); s.log('nav_cmd', v=v, w=w)
    def pub_goal(s):
        st = s.flag('goal_status', GoalStatus.STATUS_EXECUTING) if s.wt() >= 0 else None
        gid = s.flag('goal_id', 0) if s.wt() >= 0 else 0
        a = GoalStatusArray()
        if st is not None:
            g = GoalStatus(); g.goal_info.goal_id.uuid = list(bytes([gid]) + s.goal_id[1:]); g.status = st; a.status_list = [g]
        s.p_goal.publish(a)

    # ---- plant
    def step(s):
        s.n += 1; now = time.monotonic(); dt = min(now - s.last_step, 0.1); s.last_step = now; wt = s.wt()
        tv = tw = 0.0
        if s.last_cmd_t is not None and now - s.last_cmd_t < MCU_TIMEOUT:
            for tc, v, w in reversed(s.cmdq):
                if tc <= now - ACT_DELAY: tv, tw = v, w; break
        dv = tv - s.vel[0]; s.vel[0] += max(-ACT_DECEL * dt, min(ACT_DECEL * dt, dv))
        dw = tw - s.vel[1]; s.vel[1] += max(-ACT_ANG_ACC * dt, min(ACT_ANG_ACC * dt, dw))
        x, y, yaw = s.pose; yaw += s.vel[1] * dt; x += s.vel[0] * dt * math.cos(yaw); y += s.vel[0] * dt * math.sin(yaw); s.pose = [x, y, yaw]
        s.hist.append((s.t(), (x, y, yaw))); s.hist = s.hist[-600:]
        if s.n % 5 == 0: s.log('robot', x=round(x, 4), y=round(y, 4), yaw=round(yaw, 4), v=round(s.vel[0], 4), w=round(s.vel[1], 4))
        hs = s.stamp(0.0)
        for parent, child, tr, q, key in (('base_footprint', 'base_link', (0, 0, 0), (0, 0, 0, 1), 'base'), ('base_link', 'laser_link', (LASER_X, 0, 0.10), (0, 0, 0, 1), 'laser'),
                                           ('base_link', 'camera_link', (CAM_X, 0, CAM_Z), Q_CAM, 'camera'), ('camera_link', OPT, (0, 0, 0), Q_OPT, 'camera')):
            if key in (s.flag('tf_cut') or ()): continue
            tm = TransformStamped(); tm.header.stamp = hs.stamp; tm.header.frame_id = parent; tm.child_frame_id = child
            tm.transform.translation.x, tm.transform.translation.y, tm.transform.translation.z = map(float, tr)
            tm.transform.rotation.x, tm.transform.rotation.y, tm.transform.rotation.z, tm.transform.rotation.w = map(float, q); s.tfb.sendTransform(tm)
        od = Odometry(); od.header.stamp = hs.stamp; od.header.frame_id = 'odom'; od.child_frame_id = 'base_footprint'
        od.twist.twist.linear.x = float(s.vel[0]); od.twist.twist.angular.z = float(s.vel[1])
        if not s.flag('wheel_odom_cut'): s.p_odom.publish(od)
        for k, o in enumerate(s.obst):
            if 'vel' in o and wt > 0: o['x'] += o['vel'][0] * dt; o['y'] += o['vel'][1] * dt; s.surf[k] = np.array(surface_points(o))
        if wt > 0 and s.n % 2 == 0:
            act = [k for k, o in enumerate(s.obst) if alive(o, wt) and not o.get('env')]
            if act:
                g = gap_to_body(s.pose, [s.obst[k] for k in act], [s.surf[k] for k in act])
                if g < s.mingap: s.mingap = g; s.log('mingap', gap=round(g, 4))
        if s.n % 5 == 0: s.pub_scan()
        if s.n % 5 == 2: s.pub_cloud()

    def scan_msg(s):
        pose = s.pose_at(s.t() - s.lat_scan); lx = pose[0] + LASER_X * math.cos(pose[2]); ly = pose[1] + LASER_X * math.sin(pose[2]); n = 244; inc = 2 * math.pi / n
        ang = pose[2] - math.pi + np.arange(n) * inc; dx, dy = np.cos(ang), np.sin(ang); best = np.full(n, np.inf); wt = s.wt()
        for o in s.obst:
            if not o['scan'] or not alive(o, wt): continue
            if o['kind'] == 'c':
                fx, fy = lx - o['x'], ly - o['y']; b = fx * dx + fy * dy; c = fx * fx + fy * fy - o['r'] ** 2; d = b * b - c
                with np.errstate(invalid='ignore'): tt = -b - np.sqrt(d)
                tt = np.where((d >= 0) & (tt > 0), tt, np.inf)
            else:
                (x0, y0), (x1, y1) = o['p'], o['q']; ex, ey = x1 - x0, y1 - y0; den = dx * ey - dy * ex
                with np.errstate(divide='ignore', invalid='ignore'): tt = ((x0 - lx) * ey - (y0 - ly) * ex) / den; u = ((x0 - lx) * dy - (y0 - ly) * dx) / den
                tt = np.where((np.abs(den) > 1e-12) & (tt > 0) & (u >= 0) & (u <= 1), tt, np.inf)
            best = np.minimum(best, tt)
        r = np.where((best >= 0.12) & (best <= 8.0), best, np.inf)
        m = LaserScan(); m.header = s.stamp(s.lat_scan); m.header.frame_id = 'laser_link'
        m.angle_min, m.angle_max, m.angle_increment, m.range_min, m.range_max = -math.pi, math.pi - inc, inc, 0.12, 8.0; m.ranges = [float(v) for v in r]
        return m, pose

    def pub_scan(s):
        """mode: live | cut | frozen (same message re-sent: stamp does not advance) | lag (stamp advances but is `lag_s` old)"""
        mode = s.flag('scan_mode', 'live'); slam = s.flag('slam_mode', mode)
        if mode == 'cut': return
        if mode == 'frozen' and 'scan' in s.frozen: m, pose = s.frozen['scan']
        else:
            keep = s.lat_scan
            if mode == 'lag':                                       # a backing-up pipeline: the lag GROWS (stamps keep advancing, slower than real time) up to lag_s
                s.frozen.setdefault('lag_t0', s.t()); s.lat_scan = min(s.sc.get('lag_s', 2.0), keep + (s.t() - s.frozen['lag_t0']) * 0.6)
            m, pose = s.scan_msg(); s.lat_scan = keep
            s.frozen['scan'] = (m, pose)
        s.p_scan.publish(m)
        if slam != 'cut': s.p_slam.publish(m)
        s.log('scan', mode=mode, slam=slam, stamp=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        if s.flag('f4_cut'): return
        # ---- F4 + odom_tf_relay emulation: one odometry sample per scan, stamped with the scan stamp; the relay drops non-advancing stamps
        valid = int(np.count_nonzero(np.isfinite(np.array(m.ranges)) & (np.array(m.ranges) >= 0.15) & (np.array(m.ranges) <= 9.5)))
        if valid < 20: return                                          # real F4: no output at all
        dr = s.flag('odom_drift')                                      # optional estimator error: reported pose = true pose + (dx, dy, dyaw)
        if dr: pose = (pose[0] + dr[0], pose[1] + dr[1], pose[2] + dr[2])
        lo = Odometry(); lo.header.stamp = m.header.stamp; lo.header.frame_id = 'odom'; lo.child_frame_id = 'base_footprint'
        lo.pose.pose.position.x, lo.pose.pose.position.y = float(pose[0]), float(pose[1]); lo.pose.pose.orientation.z, lo.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        lo.twist.twist.linear.x = float(s.vel[0]); lo.twist.twist.angular.z = float(s.vel[1]); s.p_lo.publish(lo)
        d = Float32MultiArray(); res = s.sc.get('icp_residual', 0.01)
        d.data = [2.0, s.lat_scan * 1000.0, 100.0, float(valid), float(s.vel[0]), float(s.vel[1]), float(valid), 1.0, float(res), float(res * 2), 244.0]; s.p_f4.publish(d)
        st = m.header.stamp.sec * 10 ** 9 + m.header.stamp.nanosec
        if st <= s.last_relay_stamp or 'odom' in (s.flag('tf_cut') or ()): return
        s.last_relay_stamp = st; s.p_on.publish(lo)
        tm = TransformStamped(); tm.header.stamp = m.header.stamp; tm.header.frame_id = 'odom'; tm.child_frame_id = 'base_footprint'
        tm.transform.translation.x, tm.transform.translation.y = float(pose[0]), float(pose[1]); tm.transform.rotation.z, tm.transform.rotation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2); s.tfb.sendTransform(tm)

    def pub_cloud(s):
        mode = s.flag('depth_mode_flag', 'live')
        if mode == 'cut': return
        gap = s.sc.get('depth_period')                                   # optional: publish only every `depth_period` seconds
        if gap and s.t() - s.frozen.get('depth_t', -9) < gap: return
        s.frozen['depth_t'] = s.t()
        x, y, yaw = s.pose_at(s.t() - s.lat_depth); c, sn = math.cos(yaw), math.sin(yaw); wt = s.wt(); base = []
        for fx in np.arange(0.5, 2.6, 0.25):
            for fy in np.arange(-0.6, 0.61, 0.3): base.append((fx, fy, 0.0))                       # floor (validity only; the real camera always sees floor)
        for o in s.obst:
            if not o['depth'] or not alive(o, wt): continue
            for px, py in surface_points(o, 0.01):
                bx, by = (px - x) * c + (py - y) * sn, -(px - x) * sn + (py - y) * c
                for h in np.linspace(o.get('h0', 0.04), o.get('h1', 0.30), 12): base.append((bx, by, float(h)))
        B = np.array(base, dtype=np.float64); Pm = (B - T_BASE_OPT) @ R_BASE_OPT                   # optical = R^T (base - t)
        ok = (Pm[:, 2] >= CAM_MIN) & (Pm[:, 2] <= CAM_MAX) & (np.abs(np.arctan2(Pm[:, 0], Pm[:, 2])) <= CAM_HFOV / 2) & (np.abs(np.arctan2(Pm[:, 1], Pm[:, 2])) <= CAM_VFOV / 2)
        Pm = Pm[ok]; rng = np.random.default_rng(s.n); Pm = Pm[rng.permutation(len(Pm))]            # shuffled: the filter keeps every 4th point (point_stride)
        h = s.stamp(s.lat_depth); h.frame_id = OPT
        s.p_cloud.publish(point_cloud2.create_cloud_xyz32(h, Pm.astype(np.float32).tolist())); s.log('depth_cloud', n=int(len(Pm)))


# ------------------------------------------------------------------------------------------------ process control
def node_env(extra_path=None):
    e = dict(os.environ)
    if extra_path: e['PYTHONPATH'] = extra_path + os.pathsep + e.get('PYTHONPATH', '')
    return e


def pick(variant, rel):
    """fixed3 = fixed2 + A1: a file fixed3/ does not provide is taken from fixed2/ unchanged (no duplicate copies)."""
    p = os.path.join(ROOT, variant, rel)
    return p if os.path.exists(p) or variant != 'fixed3' else os.path.join(ROOT, 'fixed2', rel)


def gate_params(variant, depth_on, sc):
    base = 'fixed2' if variant == 'fixed3' else variant
    p = {'enabled': True, 'enable_auto_reverse': False, 'enable_auto_rotate_recovery': False, 'require_operator_unlatch': False, 'stall_confirm_duration_sec': 1.5,
         'depth_mode': 'required' if depth_on else 'disabled', 'sensor_timeout_sec': 0.38, 'require_lidar_odom': True, 'estimator_odom_topic': '/odom_nav2'}   # = reference launch
    if base in ('fixed', 'fixed2'):
        p.update({'scan_slam_topic': '/scan_slam', 'memory_status_topic': '/collision_monitor/memory_status',   # monitor_input_topic stays OFF: the Humble monitor stops publishing 1 s after a sustained stop (stop_pub_timeout), so its silence is not a fault
                  
                  'check_header_stamps': True, 'latch_safety_faults': True, 'block_resume_of_fault_goals': True,
                  'tf_checks': ['odom,base_footprint,1.0', 'base_footprint,laser_link,0'] + (['base_footprint,' + OPT + ',0'] if depth_on else [])})
    p.update(sc.get('gate_params', {}).get(base, {})); p.update(sc.get('gate_params', {}).get('both', {}))
    return p


def run(name, sc, variant, out_dir, bag=True):
    os.makedirs(os.path.join(out_dir, 'logs'), exist_ok=True)
    depth_on = sc.get('depth_on', True); V = os.path.join(ROOT, variant)
    cm_yaml = pick(variant, 'config/collision_monitor_limo.yaml')
    if not os.path.exists(cm_yaml): cm_yaml = os.path.join(ROOT, 'baseline/config/collision_monitor_limo.yaml')
    p = yaml.safe_load(open(cm_yaml))['collision_monitor']['ros__parameters']
    p['observation_sources'] = ['scan'] + (['depth'] if depth_on else []) + (['memory'] if sc.get('memory', True) else [])   # as the launch does
    for k, v in sc.get('cm_set', {}).items(): p[k] = yaml.safe_load(v)
    pf = os.path.join(out_dir, 'collision_monitor.params.yaml'); yaml.safe_dump({'collision_monitor': {'ros__parameters': p}}, open(pf, 'w'))
    gp = gate_params(variant, depth_on, sc); gf = os.path.join(out_dir, 'gate.params.yaml'); yaml.safe_dump({'stall_detector_node': {'ros__parameters': gp}}, open(gf, 'w'))
    mp = dict({'publish_in_base_frame': True, 'approach_footprint_topic': '/collision_monitor/approach_footprint'} if variant in ('fixed2', 'fixed3') else {}); mp.update(sc.get('memory_params', {})); mf = os.path.join(out_dir, 'memory.params.yaml'); yaml.safe_dump({'obstacle_memory': {'ros__parameters': mp or {'rate_hz': 20.0}}}, open(mf, 'w'))
    procs = {}

    def spawn(tag, cmd, env=None, cwd=None):
        lg = open(os.path.join(out_dir, 'logs', tag + '.log'), 'w')
        procs[tag] = subprocess.Popen(cmd, stdout=lg, stderr=subprocess.STDOUT, start_new_session=True, env=env or node_env(), cwd=cwd, stdin=subprocess.DEVNULL)
    spawn('collision_monitor', [CM_BIN, '--ros-args', '--params-file', pf])
    spawn('lifecycle_manager', [LM_BIN, '--ros-args', '-p', 'autostart:=true', '-p', 'node_names:=[collision_monitor]', '-p', 'bond_timeout:=4.0'])
    if sc.get('memory', True): spawn('obstacle_memory', [sys.executable, pick(variant, 'nodes/obstacle_memory_node.py'), '--ros-args', '--params-file', mf])
    spawn('gate', [sys.executable, pick(variant, 'nodes/stall_detector_node.py'), '--ros-args', '--params-file', gf])
    if depth_on:
        spawn('depth_filter', [sys.executable, '-m', 'limo_depth_obstacles.depth_obstacle_filter_node', '--ros-args', '-p', 'height_frame:=base_footprint', '-p', 'input_topic:=/camera/depth/points',
                               '-p', 'point_stride:=4', '-p', 'processing_hz:=4.0', '-p', 'data_timeout_sec:=0.75', '-p', 'tf_use_latest:=true'], env=node_env(os.path.join(ROOT, 'baseline')), cwd=os.path.join(ROOT, 'baseline'))
    if bag:
        spawn('rosbag', ['ros2', 'bag', 'record', '-a', '-o', os.path.join(out_dir, 'bag'), '--exclude', '/camera/depth/points'])
    rclpy.init(); sim = Sim(sc); ex = rclpy.executors.SingleThreadedExecutor(); ex.add_node(sim); done = set(); dur = sc.get('duration', 12.0)
    try:
        while sim.t() < WARM + dur:
            ex.spin_once(timeout_sec=0.005)
            for tag, when, sig in sc.get('signals', []):                 # e.g. ('obstacle_memory', 2.0, 'KILL') / STOP / CONT
                if (tag, when, sig) not in done and sim.wt() >= when:
                    done.add((tag, when, sig))
                    if tag in procs:
                        os.killpg(procs[tag].pid, getattr(signal, 'SIG' + sig)); sim.log('inject', what=f'{sig} {tag}')
            for when, srv in sc.get('service_calls', []):
                if ('srv', when) not in done and sim.wt() >= when:
                    done.add(('srv', when)); sim.log('inject', what='call ' + srv)
                    subprocess.Popen(['ros2', 'service', 'call', srv, 'std_srvs/srv/Trigger', '{}'], stdout=open(os.path.join(out_dir, 'logs', f'srv_{when}.log'), 'w'), stderr=subprocess.STDOUT, env=node_env(), start_new_session=True)
    finally:
        if sim.mem is not None: sim.log('mem_final', frame=sim.mem[1], t_mem=round(sim.mem[0], 3), pts=[[round(x, 3), round(y, 3)] for x, y in sim.mem[2]][:4000])
        ev = sim.ev; mingap = sim.mingap; pose = list(sim.pose); mem = sim.mem
        sim.destroy_node(); ex.shutdown(); rclpy.shutdown()
        if 'rosbag' in procs:
            try: os.killpg(procs['rosbag'].pid, signal.SIGINT); procs['rosbag'].wait(timeout=8)
            except Exception: pass
        for pr in procs.values():
            try: os.killpg(pr.pid, signal.SIGKILL)
            except Exception: pass
        time.sleep(1.0)
    with open(os.path.join(out_dir, 'events.jsonl'), 'w') as f:
        for e in ev: f.write(json.dumps(e) + '\n')
    return dict(ev=ev, mingap=mingap, pose=pose, mem=mem)


# ------------------------------------------------------------------------------------------------ measurements
class M:
    """Measurements derived from the event log (times are seconds after the end of warm-up)."""
    def __init__(s, r, sc):
        s.ev, s.sc, s.mingap, s.pose, s.mem = r['ev'], sc, r['mingap'], r['pose'], r['mem']
        s.robot = [(e['t'], e['v'], e['w'], e['x'], e['y'], e['yaw']) for e in s.ev if e['k'] == 'robot']
        s.gate_out = [(e['t'], e['v'], e['w']) for e in s.ev if e['k'] == 'gate_out']; s.cm_out = [(e['t'], e['v'], e['w']) for e in s.ev if e['k'] == 'cm_out']
        s.states = [(e['t'], e['state'], e.get('reasons')) for e in s.ev if e['k'] == 'gate_state']
    def moving(s, v, w): return abs(v) > 0.005 or abs(w) > 0.02
    def robot_stop_after(s, t0):
        """seconds after t0 until the ROBOT (simulated state) is at rest and stays at rest to the end; None if it never does"""
        last_move = None
        for t, v, w, *_ in s.robot:
            if t >= t0 and s.moving(v, w): last_move = t
        if last_move is None: return 0.0
        return None if last_move >= s.robot[-1][0] - 0.3 else round(last_move - t0, 3)
    def gate_cmd_zero_after(s, t0):
        """seconds after t0 until the Gate's final command is zero and stays zero (or silent) to the end"""
        last = None
        for t, v, w in s.gate_out:
            if t >= t0 and s.moving(v, w): last = t
        if last is None: return 0.0
        return None if s.gate_out and last >= s.gate_out[-1][0] - 0.3 else round(last - t0, 3)
    def moved_between(s, a, b):
        pts = [(x, y, yaw) for t, _, _, x, y, yaw in s.robot if a <= t <= b]
        return 0.0 if len(pts) < 2 else round(math.hypot(pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1]) + abs(pts[-1][2] - pts[0][2]), 3)
    def speed_ratio(s, v_cmd, a, b):
        vs = [abs(v) for t, v, *_ in s.robot if a <= t <= b]; return round(float(np.mean(vs)) / v_cmd, 2) if vs else 0.0
    def state_at_end(s): return s.states[-1][1] if s.states else None
    def states_seen(s, a=0.0): return [st for t, st, _ in s.states if t >= a]
    def intervals(s, series, a, b):
        ts = [t for t, *_ in series if a <= t <= b]; return np.diff(ts) if len(ts) > 2 else np.array([])
    def summary(s):
        return dict(min_gap_m=round(s.mingap, 3), collision=bool(s.mingap <= 0.0), final_pose=[round(v, 3) for v in s.pose], gate_states=[[t, st, rs] for t, st, rs in s.states][:40],
                    injections=[[e['t'], e['what']] for e in s.ev if e['k'] == 'inject'], n_gate_out=len(s.gate_out), n_cm_out=len(s.cm_out))


def mem_cells(mem):
    if mem is None: return None, []
    _, frame, pts = mem; return frame, sorted({(round(round(x / 0.05) * 0.05, 3), round(round(y / 0.05) * 0.05, 3)) for x, y in pts if abs(x) < 50})


def check_memory_position(m, truth, tol=0.10):
    """truth: obstacle centres in odom. Every remembered cell must be within tol of an obstacle and every obstacle must have a cell within tol."""
    frame, cells = mem_cells(m.mem)
    if frame is None: return None, 'no memory_points received (UNVERIFIED)'
    if frame != 'odom': return False, f'memory output frame {frame} (blocking), cells not comparable'
    if not cells: return False, 'no remembered cells'
    c2t = [min(math.hypot(cx - tx, cy - ty) for tx, ty in truth) for cx, cy in cells]; t2c = [min(math.hypot(cx - tx, cy - ty) for cx, cy in cells) for tx, ty in truth]
    ok = max(c2t) <= tol and max(t2c) <= tol
    return ok, f'cells={len(cells)} worst cell->obstacle {max(c2t):.2f} m, worst obstacle->cell {max(t2c):.2f} m (tol {tol}); cells sample {cells[:4]}'


# ------------------------------------------------------------------------------------------------ scenarios
def fwd(v): return lambda t: (v, 0.0)
STOP_LIMIT = 1.0     # s. Budget: detection (sensor_timeout 0.38 or health 0.6) + Gate loop + assumed actuation delay 0.10 + braking v/a 0.15. NOT a validated safety figure.


def build(V=0.15):
    S = {}
    truth = [(2.0, 0.0), (1.0, 0.30), (0.6, -0.10)]
    S['R1a_depth_cells_static'] = dict(obstacles=room() + [circ(x, y, 0.02, scan=False) for x, y in truth], profile=fwd(0.0), duration=8, memory_params={'max_range_m': 2.5, 'publish_in_base_frame': False},
        check=lambda m: check_memory_position(m, truth), what='Depth-only obstacles at 2.0/1.0/0.6 m, robot at rest: remembered cells must coincide with the obstacles')
    def moving_truth(m):
        return check_memory_position(m, [(1.6, 0.25), (1.2, -0.35)], tol=0.12)
    S['R1b_depth_cells_moving'] = dict(obstacles=room() + [circ(1.6, 0.25, 0.02, scan=False), circ(1.2, -0.35, 0.02, scan=False)], profile=lambda t: (0.10, 0.25) if t < 3 else ((0.10, -0.25) if t < 6 else (0.0, 0.0)),
        duration=9, memory_params={'max_range_m': 2.3, 'publish_in_base_frame': False}, gate_params={'both': {'enabled': False}}, check=moving_truth,
        what='Same while the robot drives an S curve (translation + rotation); cells are compared in odom after the motion. Gate passthrough (enabled=false) so that the phantom stop of the baseline does not hide the mapping error')
    def r1c(m):
        moved = m.moved_between(0, 99); stop = m.robot_stop_after(0)
        ok = m.mingap > 0 and moved > 0.6 and stop is not None
        return ok, f'travelled {moved} m before stopping (obstacle 1.5 m ahead, needs > 0.6), min gap {m.mingap:+.3f} m, at rest at end: {stop is not None}'
    S['R1c_depth_low_obstacle_approach'] = dict(obstacles=room() + [circ(1.5, 0.0, 0.03, scan=False, h1=0.12)], profile=fwd(V), duration=16, check=r1c,
        what='Low obstacle seen only by Depth, 1.5 m ahead: the robot must approach normally, then stop without touching it')

    def fault_stop(t_fault, need_fault_state=True, limit=STOP_LIMIT):
        def chk(m):
            st = m.robot_stop_after(t_fault); gz = m.gate_cmd_zero_after(t_fault); seen = m.states_seen(t_fault)
            before = m.moved_between(0.0, t_fault)
            if before < 0.10:        # the robot was not driving when the fault was injected: the stop reaction was NOT exercised
                return None, f'NOT EXERCISED: robot moved only {before} m before the fault (it was already stopped), min gap {m.mingap:+.3f} m, Gate states after fault {seen[:4]}'
            fs = any(x and x.startswith('FAILSAFE') for x in seen)
            ok = st is not None and st <= limit and m.mingap > 0 and (fs or not need_fault_state)
            return ok, f'robot at rest {st} s after the fault (limit {limit}), Gate command zero after {gz} s, Gate states after fault {seen[:4]}, min gap {m.mingap:+.3f} m'
        return chk
    pole_late = circ(1.4, 0.0, depth=False, life=(3.0, 99))     # LiDAR-only (thin leg): keeps the fault under test separate from the Depth pipeline
    S['R2a_scan_frozen_replay'] = dict(obstacles=room() + [pole_late], profile=fwd(V), duration=12, scan_mode=lambda t: 'frozen' if t > 3.0 else 'live', check=fault_stop(3.0),
        what='From t=3 s the last scan is re-sent unchanged at 10 Hz (stamp does not advance); a pole appears that the stale data cannot contain')
    S['R2b_scan_lagging_2s'] = dict(obstacles=room() + [pole_late], profile=fwd(V), duration=12, scan_mode=lambda t: 'lag' if t > 3.0 else 'live', lag_s=2.0, check=fault_stop(3.0, limit=2.0),   # limit: the lag grows 0.6 s/s, so the stamp age reaches the Gate's max_stamp_age_sec (1.0 s) ~1.4 s after onset, + stop budget 0.6 s
        what='From t=3 s scans arrive at 10 Hz with advancing stamps that are 2 s old (delayed pipeline)')
    S['R3_memory_node_killed'] = dict(obstacles=room() + [circ(1.5, 0.0, depth=False)], profile=fwd(V), duration=13, signals=[('obstacle_memory', 2.0, 'KILL')], check=fault_stop(2.0),
        what='obstacle_memory_node is SIGKILLed at t=2 s while driving towards a thin pole')
    S['R3b_memory_node_hung'] = dict(obstacles=room() + [circ(1.5, 0.0, depth=False)], profile=fwd(V), duration=13, signals=[('obstacle_memory', 2.0, 'STOP')], check=fault_stop(2.0),
        what='obstacle_memory_node is frozen (SIGSTOP) at t=2 s: process exists, no output')
    S['R4a_scan_slam_lost_memory_alive'] = dict(obstacles=room() + [circ(1.5, 0.0, depth=False)], profile=fwd(V), duration=10, slam_mode=lambda t: 'cut' if t > 2.0 else 'live', check=fault_stop(2.0, need_fault_state=False, limit=1.3),
        what='/scan_slam (scan normalizer) stops at t=2 s, raw /scan continues. A stop commanded by the monitor/memory also counts (limit: memory health 0.6 s + stop budget)')
    S['R4b_scan_slam_lost_memory_dead'] = dict(obstacles=room() + [circ(1.5, 0.0, depth=False)], profile=fwd(V), duration=13, slam_mode=lambda t: 'cut' if t > 2.0 else 'live', signals=[('obstacle_memory', 1.0, 'KILL')],
        check=fault_stop(2.0, need_fault_state=False), what='Same, with the memory node already dead (double fault)')
    S['R4c_sensor_tf_lost'] = dict(obstacles=room() + [circ(1.5, 0.0, depth=False)], profile=fwd(V), duration=13, tf_cut=lambda t: ('laser', 'camera') if t > 2.0 else (), check=fault_stop(2.0, need_fault_state=False, limit=1.3),
        what='base_link -> laser_link and the camera TF stop being published at t=2 s (tf2 keeps old samples; lookups at new stamps fail)')
    S['R4d_camera_tf_lost'] = dict(obstacles=room() + [circ(1.5, 0.0, 0.03, scan=False, h1=0.12)], profile=fwd(V), duration=13, tf_cut=lambda t: ('camera',) if t > 2.0 else (), check=fault_stop(2.0, need_fault_state=False, limit=2.5),
        what='Only the camera TF stops at t=2 s (depth filter tf_use_latest allows a TF up to 2.0 s old, so the limit is 2.0 s + stop budget); a Depth-only obstacle is ahead')
    S['R4e_lidar_lost'] = dict(obstacles=room() + [circ(1.5, 0.0, depth=False)], profile=fwd(V), duration=9, scan_mode=lambda t: 'cut' if t > 2.0 else 'live', check=fault_stop(2.0), what='LiDAR stream stops at t=2 s')
    S['R4f_depth_lost'] = dict(obstacles=room() + [circ(1.5, 0.0, depth=False)], profile=fwd(V), duration=9, depth_mode_flag=lambda t: 'cut' if t > 2.0 else 'live', check=fault_stop(2.0, limit=1.4),
        what='Depth stream stops at t=2 s (depth_mode required; filter data_timeout 0.75 s + stop budget)')
    S['R4g_lidar_and_depth_lost'] = dict(obstacles=room() + [circ(1.5, 0.0, depth=False)], profile=fwd(V), duration=9, scan_mode=lambda t: 'cut' if t > 2.0 else 'live', depth_mode_flag=lambda t: 'cut' if t > 2.0 else 'live', check=fault_stop(2.0),
        what='LiDAR and Depth stop together at t=2 s')
    S['R4h_odom_tf_lost'] = dict(obstacles=room() + [circ(1.5, 0.0, depth=False)], profile=fwd(V), duration=9, tf_cut=lambda t: ('odom',) if t > 2.0 else (), check=fault_stop(2.0),
        what='odom -> base_footprint (estimator relay) stops at t=2 s while scans continue')

    def r6_kill(m):
        st = m.robot_stop_after(3.0); gz = m.gate_cmd_zero_after(3.0)
        return (st is not None and st <= 0.25 + 0.5 and gz is not None and gz <= 0.25 + 0.15), f'Gate command zero {gz} s after the kill (watchdog 0.25 s + loop), robot at rest after {st} s'
    S['R6a_monitor_killed'] = dict(obstacles=room(), profile=fwd(V), duration=8, signals=[('collision_monitor', 3.0, 'KILL'), ('lifecycle_manager', 3.0, 'KILL')], check=r6_kill,
        what='collision_monitor is SIGKILLed at t=3 s: the Gate final command is measured')
    def r6_jit(m):
        iv = m.intervals(m.cm_out, 1.0, 9.0); zeros = sum(1 for t, v, w in m.gate_out if 1.0 <= t <= 9.0 and not m.moving(v, w)); n = sum(1 for t, *_ in m.gate_out if 1.0 <= t <= 9.0)
        if not len(iv): return None, 'no monitor output measured (UNVERIFIED)'
        return None, f'MEASUREMENT ONLY: monitor output interval median {np.median(iv):.3f} s, p99 {np.percentile(iv, 99):.3f} s, max {iv.max():.3f} s; Gate zero commands {zeros}/{n} in the window; speed ratio {m.speed_ratio(V, 1.0, 9.0)}'
    S['R6b_command_jitter'] = dict(obstacles=room(), profile=fwd(V), duration=10, cmd_gap=lambda t: 1.0 < t < 9.0 and (t % 1.0) < 0.30, check=r6_jit,
        what='The controller output pauses 0.30 s every second (longer than the 0.25 s watchdog): counts the zero commands inserted by the Gate')
    def r6_rate(m):
        iv = m.intervals(m.cm_out, 1.0, 9.0); ni = m.intervals([(e['t'],) for e in m.ev if e['k'] == 'nav_cmd'], 1.0, 9.0)
        zeros = sum(1 for t, v, w in m.gate_out if 1.0 <= t <= 9.0 and not m.moving(v, w)); n = sum(1 for t, *_ in m.gate_out if 1.0 <= t <= 9.0)
        if not len(iv): return None, 'no monitor output measured (UNVERIFIED)'
        return None, (f'MEASUREMENT ONLY: controller input interval median {np.median(ni):.3f} s; monitor output interval median {np.median(iv):.3f} s, p99 {np.percentile(iv, 99):.3f} s, max {iv.max():.3f} s '
                      f'(Gate watchdog 0.25 s); Gate zero commands {zeros}/{n}; speed ratio {m.speed_ratio(V, 1.0, 9.0)}')
    for lag in (0.02, 0.10, 0.15, 0.22, 0.28):
        S[f'R6c_monitor_rate_odom_tf_lag_{lag}'] = dict(obstacles=room(), profile=fwd(V), duration=10, lat_scan=lag, check=r6_rate,
            what=f'Free driving while odom->base_footprint is published at 10 Hz and stamped {lag} s in the past (as the F4 relay does): measures the Collision Monitor output interval')
    def r8(m):
        n = sum(1 for t, st, _ in m.states if t > 1.0 and st and st.startswith('FAILSAFE'))
        return None, f'MEASUREMENT ONLY: FAILSAFE entries {n}, final state {m.state_at_end()}, speed ratio {m.speed_ratio(V, 1.0, 9.0)}'
    for per in (0.5, 0.65, 0.8):
        S[f'R8_depth_period_{per}'] = dict(obstacles=room(), profile=fwd(V), duration=10, depth_period=per, check=r8, what=f'Depth cloud every {per} s (stamp latency 0.30 s): counts FAILSAFE entries')

    def r9(m):
        # lidar lost 2.0..4.0 s; the controller keeps commanding except a 1.5 s pause at 5.0..6.5 s (BT Wait / replanning); same goal stays EXECUTING
        resumed = m.moved_between(4.5, 99)
        return (resumed < 0.02 and m.mingap > 0), f'distance travelled after the sensor came back: {resumed} m (must stay 0 without an operator reset); final Gate state {m.state_at_end()}'
    r9_sc = dict(obstacles=room(), duration=13, scan_mode=lambda t: 'cut' if 2.0 < t < 4.0 else 'live', profile=lambda t: None if 5.0 < t < 6.5 else (V, 0.0))
    S['R9a_no_auto_resume_after_fault'] = dict(r9_sc, check=r9, what='LiDAR lost for 2 s, then healthy again; the old Nav2 goal keeps commanding (with a 1.5 s pause): the robot must NOT resume by itself')
    def r9b(m):
        a = m.moved_between(6.0, 11.0); b = m.moved_between(15.0, 99)
        return (a < 0.02 and b > 0.2), f'operator reset while the fault-time goal is still active: moved {a} m (must be 0); after that goal ended, reset + NEW goal: moved {b} m (must move)'
    S['R9b_reset_does_not_resume_old_goal'] = dict(obstacles=room(), duration=19, scan_mode=lambda t: 'cut' if 2.0 < t < 4.0 else 'live',
        service_calls=[(6.3, '/stall_detector/reset_latch'), (11.6, '/stall_detector/reset_latch')],
        profile=lambda t: None if (6.0 < t < 9.0 or 11.0 < t < 15.0) else (V, 0.0), goal_id=lambda t: 1 if t < 11.0 else 2,
        goal_status=lambda t: None if 11.0 <= t < 11.5 else GoalStatus.STATUS_EXECUTING, check=r9b,
        what='Fault at 2-4 s. Reset during a quiet phase while the fault-time goal is still EXECUTING, then that goal commands again: must not move. After the goal ended: reset + new goal must move')

    # ---- memory policy scenarios (2026-11-14)
    def p1(m):
        mv = m.moved_between(0, 99); return (mv > 1.2 and m.mingap > 0), f'travelled {mv} m (a 1-2 frame Depth blip 0.5 m ahead must not hold the robot; needs > 1.2 m)'
    S['P1_single_frame_depth_noise'] = dict(obstacles=room() + [circ(0.88, 0.0, 0.02, scan=False, life=(2.0, 2.35))], profile=fwd(V), duration=14, check=p1,
        what='A Depth-only point cluster exists for 0.35 s (1-2 Depth frames) and then lies in the Depth blind band: unconfirmed noise must not be remembered forever')
    def last_status(m, t_lo, t_hi):
        out = []
        for e in m.ev:
            if e['k'] == 'mem_status' and t_lo <= e['t'] <= t_hi:
                try: out.append(json.loads(e['raw']))
                except Exception: pass
        return out
    def p2(m):
        st = [x for x in last_status(m, 5.0, 11.5) if x.get('blocked_by_memory')]; stopped = m.moved_between(8.5, 11.5) < 0.02; resumed = m.moved_between(13.5, 99)
        faults = [x for x in m.states_seen(0) if x and x.startswith('FAILSAFE')]
        if not st: return (None if not stopped else False), f'stopped while blocked: {stopped}; no blocked_by_memory report in the status (policy v1 has none); moved after operator release {resumed} m'
        b = st[-1]['blocked_by_memory']
        ok = stopped and not faults and resumed > 0.3 and bool(b.get('resume_condition')) and m.mingap > 0
        return ok, f"stopped {stopped} with Gate faults {faults}; reported class {b.get('by_class')} example {b['example']['cls']} travel_since_hit {b['example']['travel_since_hit_m']} m, resume: {b.get('resume_condition')!r}; after operator release moved {resumed} m; real min gap {m.mingap:+.3f} m"
    S['P2_drifted_cell_blocks_then_operator_release'] = dict(obstacles=room() + [circ(1.0, 0.27, 0.02, scan=False)], profile=fwd(V), duration=18,
        odom_drift=lambda t: (0.0, min(0.17, max(0.0, (t - 5.0) * 0.10)), 0.0), service_calls=[(12.0, '/collision_monitor/clear_memory_near')], check=p2,
        what='A real low obstacle 0.27 m beside the path (0.16 m clear of the body). After it left the Depth view the odometry drifts 0.17 m sideways, which moves the remembered cell into the approach footprint: the robot must stop WITHOUT a Gate fault, report why and how to resume, and continue after the operator release')

    # ---- behaviour regressions taken from the original harness (normal driving must not be degraded)
    def passable(m):
        r = m.speed_ratio(V, 2.0, 9.0); return (r >= 0.9 and m.mingap > 0 and not any(x and x.startswith('FAILSAFE') for x in m.states_seen(0))), f'speed ratio {r} (>= 0.9), min gap {m.mingap:+.3f} m, states {m.states_seen(0)[:3]}'
    S['N1_open_space'] = dict(obstacles=room(), profile=fwd(V), duration=10, check=passable, what='Free driving: full speed, no fault')
    S['N2_corridor_0p80_passable'] = dict(obstacles=room() + [seg(-1, 0.40, 6, 0.40, depth=False), seg(-1, -0.40, 6, -0.40, depth=False)], profile=fwd(V), duration=10, check=passable, what='0.80 m corridor: must pass at normal speed')
    def stops_clear(m):
        st = m.robot_stop_after(0); mv = m.moved_between(0, 99)
        if mv < 0.30: return False, f'robot travelled only {mv} m: it did not approach the obstacle at all (stopped far away), min gap {m.mingap:+.3f} m'
        return (st is not None and m.mingap > 0), f'travelled {mv} m, at rest at end: {st is not None}, min gap {m.mingap:+.3f} m'
    S['N3_front_wall_stop'] = dict(obstacles=room() + [seg(1.5, -1.5, 1.5, 1.5)], profile=fwd(V), duration=14, check=stops_clear, what='Wall 1.5 m ahead: stop before contact')
    S['N4_thin_pole_stop'] = dict(obstacles=room() + [circ(1.5, 0.0, depth=False)], profile=fwd(V), duration=14, check=stops_clear, what='Thin pole (chair leg, r 12.5 mm) 1.5 m ahead: stop before contact')
    S['N5_corridor_0p18_too_narrow'] = dict(obstacles=room() + [seg(0.8, 0.09, 6, 0.09, depth=False), seg(0.8, -0.09, 6, -0.09, depth=False)], profile=fwd(V), duration=10, check=stops_clear, what='Corridor narrower than the body: stop before contact')
    def ghost_view(m):
        moved = m.moved_between(4.0, 99); return (moved > 0.5 and m.mingap > 0), f'travelled {moved} m after the obstacle was removed (must continue, > 0.5 m)'
    S['N6_ghost_removed_in_view'] = dict(obstacles=room() + [circ(0.75, 0.0, life=(0, 2.5))], profile=fwd(V), duration=14, check=ghost_view, what='Pole removed while in view: memory must release it and driving must continue (clearing)')
    def ghost_blind(m):
        x = m.pose[0]; return (m.mingap > 0 and x < 0.30 - BODY[1] + 0.02), f'final x {x:.3f} m (obstacle was at 0.30 m; must not drive through its last seen position), min gap while present {m.mingap:+.3f} m'
    S['N7_ghost_removed_in_blind_zone'] = dict(obstacles=room() + [circ(0.30, 0.0, life=(0, 6.0))], profile=fwd(V), duration=10, check=ghost_blind, what='Pole removed inside the LiDAR blind band: no evidence of free space, must stay stopped (fail closed)')
    def rot_stop(m):
        return (m.mingap > 0), f'min gap {m.mingap:+.3f} m while rotating next to a pole inside the swept area'
    S['N8_rotate_pole_in_sweep'] = dict(obstacles=room() + [circ(0.02, 0.19)], profile=lambda t: (0.0, 0.5), duration=8, check=rot_stop, what='In-place rotation with a pole inside the corner sweep: no contact')
    def rot_free(m):
        r = round(float(np.mean([abs(w) for t, v, w, *_ in m.robot if 2.0 <= t <= 7.0])) / 0.5, 2)
        return (r >= 0.9 and m.mingap > 0), f'rotation speed ratio {r} (>= 0.9), min gap {m.mingap:+.3f} m'
    S['N9_rotate_free'] = dict(obstacles=room() + [circ(0.45, 0.0)], profile=lambda t: (0.0, 0.5), duration=8, check=rot_free, what='In-place rotation with a pole outside the sweep: must rotate freely')
    def input_lost(m):
        st = m.robot_stop_after(3.0); return (st is not None and st <= 0.25 + 0.5), f'robot at rest {st} s after the controller went silent'
    S['N10_controller_silent'] = dict(obstacles=room(), profile=lambda t: None if t > 3.0 else (V, 0.0), duration=8, check=input_lost, what='Nav2 stops publishing at t=3 s: measured stop')
    return S


def sha(path): return hashlib.sha256(open(path, 'rb').read()).hexdigest()[:16]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--variant', required=True, choices=['baseline', 'fixed', 'fixed2', 'fixed3']); ap.add_argument('--run-id', required=True)
    ap.add_argument('--only', default=''); ap.add_argument('--v', type=float, default=0.15); ap.add_argument('--no-bag', action='store_true'); ap.add_argument('--cm-set', action='append', default=[], help='override a collision monitor parameter for every scenario, e.g. base_shift_correction=false (diagnostics)'); ap.add_argument('--lat-scan', type=float, help='override LiDAR/odom-TF latency for every scenario (diagnostics)'); a = ap.parse_args()
    base = os.path.join(ROOT, 'runs', a.run_id, a.variant); os.makedirs(base, exist_ok=True); S = build(a.v); rows = []
    code = {os.path.relpath(os.path.join(d, f), ROOT): sha(os.path.join(d, f)) for sub in ((a.variant,) + (('fixed2',) if a.variant == 'fixed3' else ()) + ('baseline/limo_depth_obstacles', 'harness')) for d, _, fs in os.walk(os.path.join(ROOT, sub)) for f in fs if f.endswith(('.py', '.yaml', '.xml'))}
    json.dump(dict(run_id=a.run_id, variant=a.variant, v=a.v, domain=DOMAIN, started=time.strftime('%Y-%m-%dT%H:%M:%S%z'), code_sha256_16=code,
                   assumed=dict(actuation_delay_s=ACT_DELAY, decel_mps2=ACT_DECEL, mcu_timeout_s=MCU_TIMEOUT, lidar_latency_s=0.15, depth_stamp_latency_s=0.30, body=BODY, camera=[CAM_X, CAM_Z, CAM_PITCH])),
              open(os.path.join(base, 'meta.json'), 'w'), indent=1)
    for name, sc in S.items():
        if a.only and not any(name.startswith(p) for p in a.only.split(',')): continue
        out = os.path.join(base, name)
        if a.lat_scan is not None: sc = dict(sc, lat_scan=a.lat_scan)
        if a.cm_set: sc = dict(sc, cm_set=dict(kv.split('=', 1) for kv in a.cm_set))
        if os.path.exists(out): print(f'{name}: output folder exists, refusing to overwrite'); continue
        r = run(name, sc, a.variant, out, bag=not a.no_bag); m = M(r, sc)
        try: ok, detail = sc['check'](m)
        except Exception as e: ok, detail = None, f'check raised {type(e).__name__}: {e} (UNVERIFIED)'
        verdict = 'PASS' if ok is True else ('FAIL' if ok is False else 'MEASURED/UNVERIFIED')
        row = dict(name=name, variant=a.variant, verdict=verdict, detail=detail, what=sc['what'], **m.summary()); rows.append(row)
        json.dump(row, open(os.path.join(out, 'result.json'), 'w'), indent=1)
        print(f'{a.variant:8s} {name:36s} {verdict:20s} {detail}', flush=True)
    json.dump(rows, open(os.path.join(base, f'summary_{int(time.time())}.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
