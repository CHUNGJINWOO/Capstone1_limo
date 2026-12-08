#!/usr/bin/env python3
"""[Claude-06] 배포 ICP 노드(원본 파일 그대로, sha256 6e8246a7) NaN·Inf 반례. rclpy·메시지는 대체 모듈(ROS 실행 없음).
합성 방에서 0.14 m/s 직진. 대조: 정상 입력은 이동을 따라가야 한다."""
import hashlib, importlib.util, math, sys, types
from pathlib import Path
from types import SimpleNamespace
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'icp'))
import synth
SRC = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/capstone_ws/src/limo_capstone/limo_capstone/lidar_scan_matcher_odom_node.py')
assert hashlib.sha256(SRC.read_bytes()).hexdigest().startswith('6e8246a7')


class _Pub:
    def __init__(self): self.msgs = []
    def publish(self, m): self.msgs.append(m)


class _Node:
    def __init__(self, *a, **k): self._p = {}
    def has_parameter(self, n): return n in self._p
    def declare_parameter(self, n, v): self._p[n] = OVERRIDE.get(n, v)
    def get_parameter(self, n): return SimpleNamespace(value=self._p[n])
    def create_subscription(self, *a, **k): return None
    def create_publisher(self, *a, **k): return _Pub()
    def get_logger(self): return SimpleNamespace(info=lambda *a: None, warn=lambda *a: None, error=lambda *a: None)
    def get_clock(self): return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=0))


class _Odom:
    def __init__(self):
        v = lambda: SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.header = SimpleNamespace(stamp=None, frame_id='')
        self.child_frame_id = ''
        self.pose = SimpleNamespace(pose=SimpleNamespace(position=v(), orientation=None), covariance=[0.0] * 36)
        self.twist = SimpleNamespace(twist=SimpleNamespace(linear=v(), angular=v()), covariance=[0.0] * 36)


def stub(name, **attrs):
    m = types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name] = m


stub('rclpy'); stub('rclpy.node', Node=_Node); stub('rclpy.qos', qos_profile_sensor_data=None)
for pkg, names in (('sensor_msgs', ['LaserScan']), ('nav_msgs', ['Odometry']), ('geometry_msgs', ['Quaternion']), ('std_msgs', ['Float32MultiArray'])):
    stub(pkg); stub(pkg + '.msg', **{n: (_Odom if n == 'Odometry' else (lambda *a, **k: SimpleNamespace())) for n in names})
spec = importlib.util.spec_from_file_location('icpnode', SRC); N = importlib.util.module_from_spec(spec); spec.loader.exec_module(N)
OVERRIDE = {}


def scans(seed=0):
    s, truth, _ = synth.generate('room_straight', seed)
    return s, truth


def run(edit=lambda i, s: None, override=None, n=170):
    OVERRIDE.clear(); OVERRIDE.update(override or {})
    node = N.LidarScanMatcherOdomNode()
    S, truth = scans()
    crashed = None
    for i, s in enumerate(S[:n]):
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=int(s.t), nanosec=int((s.t % 1) * 1e9))), ranges=s.ranges.copy(),
                              angle_min=s.angle_min, angle_increment=s.angle_increment, range_min=s.range_min, range_max=s.range_max)
        edit(i, msg)
        try:
            node.on_scan(msg)
        except Exception as e:
            crashed = '%s: %s (스캔 %d)' % (type(e).__name__, str(e)[:60], i); break
    o = node.pub_odom.msgs
    xs = np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x] for m in o]) if o else np.zeros((0, 3))
    inl = [m.data[3] for m in node.pub_lat.msgs]
    return node, xs, inl, truth, crashed


def report(name, **kw):
    node, xs, inl, truth, crashed = run(**kw)
    if crashed:
        print('%-44s 예외 %s' % (name, crashed)); return
    fin = bool(np.isfinite(xs).all()) if len(xs) else True
    true_x = truth[min(len(truth) - 1, 169), 0] - truth[0, 0]
    tail = inl[-50:] if inl else []
    print('%-44s 출력 %3d개 | 마지막 x %.3f m (참 %.3f) | 끝 50개 |vx| 최대 %.3f | inlier 끝 50 중앙 %s | 모두 유한 %s' % (
        name, len(xs), xs[-1, 0] if len(xs) else float('nan'), true_x, np.abs(xs[-50:, 2]).max() if len(xs) else float('nan'),
        None if not tail else float(np.median(tail)), fin), flush=True)


def setf(field, val, at):
    def e(i, m):
        if i in at:
            setattr(m, field, val)
    return e


def nan_ranges(at, frac):
    rng = np.random.default_rng(1)
    def e(i, m):
        if i in at:
            m.ranges = m.ranges.copy(); sel = rng.random(len(m.ranges)) < frac; m.ranges[sel] = np.nan
    return e


report('대조: 정상 입력')
report('range 50% NaN (전 구간)', edit=nan_ranges(range(170), 0.5))
report('range_min=NaN, range_max=NaN (전 구간)', edit=lambda i, m: (setattr(m, 'range_min', float('nan')), setattr(m, 'range_max', float('nan'))))
for f in ('angle_min', 'angle_increment'):
    for v in (float('nan'), float('inf')):
        report('%s=%s 첫 스캔 1개만' % (f, v), edit=setf(f, v, {0}))
        report('%s=%s 중간 스캔 1개(40)' % (f, v), edit=setf(f, v, {40}))
report('angle_increment=1e308 첫 스캔 1개만', edit=setf('angle_increment', 1e308, {0}))
report('angle_increment=0 첫 스캔 1개만', edit=setf('angle_increment', 0.0, {0}))
for p in ('laser_x_offset', 'max_correspondence_dist'):
    for v in (float('nan'), float('inf'), -1.0 if p == 'max_correspondence_dist' else 1e9):
        report('매개변수 %s=%s' % (p, v), override={p: v})
report('매개변수 max_icp_iterations=0', override={'max_icp_iterations': 0})
report('stamp 역행 1회(40)', edit=lambda i, m: i == 40 and setattr(m.header, 'stamp', SimpleNamespace(sec=0, nanosec=0)))

print('\n== 비 NaN: 첫 keyframe이 이후 장면과 맞지 않으면 회복하는가 ==')
def first_fake(r0):
    def e(i, m):
        if i == 0:
            m.ranges = np.full(len(m.ranges), r0, np.float32)
    return e
for r0 in (0.16, 9.4):
    report('첫 스캔만 모든 거리 %.2f m(물체가 가림·원거리)' % r0, edit=first_fake(r0))
