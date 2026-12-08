#!/usr/bin/env python3
"""[Claude-06] ../nan/icp_nan.py의 대체 모듈 부분을 옮김(실행부 제외). 배포 ICP 노드(원본 파일 그대로, sha256 6e8246a7) NaN·Inf 반례. rclpy·메시지는 대체 모듈(ROS 실행 없음).
합성 방에서 0.14 m/s 직진. 대조: 정상 입력은 이동을 따라가야 한다."""
import hashlib, importlib.util, math, sys, types
from pathlib import Path
from types import SimpleNamespace
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'd25_icp_ekf_20261201_C6i1/icp'))
import synth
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
OVERRIDE = {}
HERE_T = Path(__file__).resolve().parent
ORIG = HERE_T.parent / 'icp/lidar_scan_matcher_odom_node.py.orig6e8246a7'
CAND = HERE_T.parent / 'icp/lidar_scan_matcher_odom_node.py'


def load(path, name):
    from importlib.machinery import SourceFileLoader
    spec = importlib.util.spec_from_loader(name, SourceFileLoader(name, str(path)))
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m


assert hashlib.sha256(ORIG.read_bytes()).hexdigest().startswith('6e8246a7')
MOD = {'orig': load(ORIG, 'icp_orig'), 'cand': load(CAND, 'icp_cand')}


def msg_of(s, t=None):
    t = s.t if t is None else t
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int(round((t % 1) * 1e9)))), ranges=s.ranges.copy(),
                           angle_min=s.angle_min, angle_increment=s.angle_increment, range_min=s.range_min, range_max=s.range_max)


def run(which, scans, edits=None, override=None, skip=()):
    """edits: {색인: 함수(msg)}. 반환: (노드, odom 목록[(t, x, y, yaw, vx)], 진단 inlier 목록)"""
    OVERRIDE.clear(); OVERRIDE.update(override or {})
    n = MOD[which].LidarScanMatcherOdomNode()
    out = []
    for i, s in enumerate(scans):
        if i in skip:
            continue
        m = msg_of(s)
        if edits and i in edits:
            edits[i](m)
        k = len(n.pub_odom.msgs)
        with np.errstate(all='ignore'):
            n.on_scan(m)
        for o in n.pub_odom.msgs[k:]:
            q = o.pose.pose.orientation
            out.append((s.t, o.pose.pose.position.x, o.pose.pose.position.y, 2 * math.atan2(q.z, q.w), o.twist.twist.linear.x))
    return n, out, [d.data[3] for d in n.pub_lat.msgs]
