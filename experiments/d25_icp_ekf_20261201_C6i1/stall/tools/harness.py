#!/usr/bin/env python3
"""[12-01] STALL 비교 공통부: 고정 사본(frozen/)의 실제 노드에 가짜 시계로 사건 목록을 넣는다. ROS 통신 없음(전용 netns에서 실행).

사건 = (시각[s], 우선순위, 종류, 값). 종류: lid(x,y) / scan(angle_min, inc, rmin, rmax, ranges) / wheel(vx,wz) / imu(gz) / cmd(vx,wz)
"""
import array
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, LaserScan

EV = Path(__file__).resolve().parents[1]
BASE_FILE = EV / 'frozen/base/stall_detector_node.py'
CAND_FILE = EV / 'frozen/cand/stall_detector_node.py'
# 현장 launch(d5_edge_real)의 판정 관련 값. 발행자 신원 검사(그래프 필요)는 재생할 수 없어 뺐고 Depth 는 끔.
FIELD = dict(require_operator_unlatch=True, enable_auto_reverse=False, depth_mode='disabled', estimator_odom_topic='/odom_nav2')
W = dict(lidar_vel_window_sec=0.8)                      # v6s1
RW = dict(**W, stall_ratio_window_sec=1.5, stall_ratio=0.8)
VARIANTS = {'V6S1': ('base', W), 'OFF': ('cand', W), 'H': ('cand', RW), 'HB': ('cand', {**RW, 'stall_blocked_wheel_mps': 0.02}),
            'HS': ('cand', {**RW, 'stall_blocked_wheel_mps': 0.02, 'stall_lowinfo_suppress': 0.015}),
            'H1': ('cand', {**RW, 'stall_ratio_from_onset': True}),
            'HB1': ('cand', {**RW, 'stall_ratio_from_onset': True, 'stall_blocked_wheel_mps': 0.02})}
_MODS = {}
_KEEP = []


def modules():
    if not _MODS:
        for key, path in (('base', BASE_FILE), ('cand', CAND_FILE)):
            sys.path.insert(0, str(path.parent))
            spec = importlib.util.spec_from_file_location('stall_' + key, path)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            _MODS[key] = mod
    return _MODS


def init_worker():
    if not rclpy.ok():
        rclpy.init()
    modules()
    rclpy.logging.set_logger_level('stall_detector_node', rclpy.logging.LoggingSeverity.FATAL)


def as_ranges(r):
    """inf/NaN 을 그대로 둔 채 LaserScan 에 넣는다(array('f') 는 메시지 설정 검사를 거치지 않는다 — 수신 메시지와 같은 값)."""
    return array.array('f', np.asarray(r, np.float32).tobytes())


class Rig:
    def __init__(self, variant):
        key, params = VARIANTS[variant]
        mod = modules()[key]
        over = [Parameter(k, value=v) for k, v in {**FIELD, **params}.items()]
        original = mod.Node.__init__

        def init(node, name, *a, **k):
            original(node, name, parameter_overrides=over)
        mod.Node.__init__ = init
        try:
            self.node = mod.StallDetectorNode()
        finally:
            mod.Node.__init__ = original
        self.mod, self.t = mod, 0.0
        stamp = LaserScan().header.stamp
        self.node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(self.t * 1e9), to_msg=lambda: stamp))

    def feed(self, kind, v):
        n = self.node
        if kind == 'lid':
            m = Odometry()
            m.pose.pose.position.x, m.pose.pose.position.y = float(v[0]), float(v[1])
            n.cb_lidar_odom(m)
            n.cb_est_odom(m)
        elif kind == 'scan':
            s = LaserScan(angle_min=v[0], angle_increment=v[1], range_min=v[2], range_max=v[3])
            s.angle_max = v[0] + v[1] * (len(v[4]) - 1)
            s.ranges = as_ranges(v[4])
            n.cb_scan(s)
        elif kind == 'wheel':
            o = Odometry()
            o.twist.twist.linear.x, o.twist.twist.angular.z = float(v[0]), float(v[1])
            n.cb_odom(o)
        elif kind == 'imu':
            if hasattr(n, 'sub_imu'):
                i = Imu()
                i.angular_velocity.z = float(v)
                n.cb_imu(i)
        else:
            c = Twist()
            c.linear.x, c.angular.z = float(v[0]), float(v[1])
            n.cb_cmd_raw(c)

    def cause(self):
        return getattr(self.node, 'stall_cause', None) or 'forward_speed'

    def close(self):
        # [d25] destroy_node에서 네이티브 segfault가 있어(원인 미확정) 파괴하지 않고 붙잡아 둔다. 작업자 프로세스가 끝나며 함께 버려진다.
        _KEEP.append(self.node)


def run_case(variant, events, t_end, onset=None):
    """첫 래치 또는 첫 fail-safe 에서 멈춘다. onset 이후의 표시 라벨 시간도 센다."""
    rig = Rig(variant)
    mod = rig.mod
    bad = {mod.STATE_FAILSAFE_SENSOR_TIMEOUT, mod.STATE_FAILSAFE_ICP_DEGRADED}
    k, n = 0, len(events)
    out = {'latch': None, 'failsafe': None, 'cause': None, 'armed': False, 'labels': {}, 'fs_why': None}
    rig.t = events[0][0]
    while rig.t <= t_end:
        while k < n and events[k][0] <= rig.t + 1e-9:
            rig.feed(events[k][2], events[k][3])
            k += 1
        rig.node.control_loop()
        st = rig.node.state
        if st == mod.STATE_NORMAL and (onset is None or rig.t < onset):
            out['armed'] = True
        a = getattr(rig.node, 'assessment', None)
        if a and onset is not None and rig.t >= onset:
            out['labels'][a['label']] = out['labels'].get(a['label'], 0.0) + 0.02
        if st == mod.STATE_STALL_LATCHED:
            out['latch'], out['cause'] = rig.t, rig.cause()
            break
        if st in bad:
            out['failsafe'] = rig.t
            out['fs_why'] = ','.join(rig.node.health_now['sensor']) if rig.node.health_now else '?'
            break
        rig.t += 0.02
    rig.close()
    return out
