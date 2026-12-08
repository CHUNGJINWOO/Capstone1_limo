#!/usr/bin/env python3
"""[Claude-06] ../nan/icp_nan.py의 대체 모듈 부분을 옮김(실행부 제외). 배포 ICP 노드(원본 파일 그대로, sha256 6e8246a7) NaN·Inf 반례. rclpy·메시지는 대체 모듈(ROS 실행 없음).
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


