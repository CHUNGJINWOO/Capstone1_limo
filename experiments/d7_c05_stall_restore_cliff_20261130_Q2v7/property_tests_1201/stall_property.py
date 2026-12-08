#!/usr/bin/env python3
"""[Claude-05 12-01] Safety Gate(stall_detector_node) 속성 시험 — ROS 통신 없이(대역 rclpy·tf2_ros, 실제 메시지 클래스) 판정 로직만.

[대상] 인자로 받은 stall_detector_node.py를 **읽기만** 해서 불러온다. 매개변수는 실차 launch(d24 `safety_command`, v6s1: STALL 창 0.8 s)
  의 값을 쓴다(depth_mode는 required와 disabled 둘 다).
[시간] 노드의 ROS 시계와 time.monotonic을 모두 모의 시각으로 바꿔 20 ms 주기로 control_loop를 돌린다.
[속성] (위반 = 반례)
  P1 0이 아닌 출력은 NORMAL(또는 STALL_PENDING) 상태에서만, 최근 0.25 s 안에 받아들인 명령이 있고, scan·LiDAR odom·바퀴 odom·추정
     odom(필요 시 depth)이 0.38 s 안에 신선할 때만 나온다.
  P2 출력은 항상 유한하고 후진(vx<0) 없고 |vx| ≤ 0.2, |wz| ≤ 0.6.
  P3 STALL_LATCHED가 된 뒤에는 받아들여진 reset 없이는 출력이 0이고 주행 가능 상태(NORMAL·PENDING)로 돌아가지 않는다
     (센서 고장 FAILSAFE로 바뀌는 것은 허용 — 이것도 reset 전에는 출력 0).
  P4 (탐지) 명령 0.1 m/s·바퀴 0.1 m/s인데 LiDAR 위치가 5 mm 잡음 안에서 서 있으면 3 s 안에 래치한다.
  P5 센서 값에 NaN·inf가 섞여도 P1~P3이 유지되고, 걸린 상태(P4의 조건)에서 LiDAR 위치·바퀴 속도가 NaN이면 계속 주행시키지 않는다.
사용: python3 -B stall_property.py <stall_detector_node.py> [시나리오 수]  (ROS 환경의 파이썬 경로 필요, 노드는 만들지 않는다)
"""
import hashlib
import importlib.util
import json
import math
import random
import sys
import types

import numpy as np

SIM = {'t': 100.0}


# ---------------------------------------------------------------- 대역 rclpy / tf2_ros
def _module(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    sys.modules[name] = m
    return m


class _Time:
    def __init__(self, t=None, **_):
        self.nanoseconds = int((SIM['t'] if t is None else t) * 1e9)

    @staticmethod
    def from_msg(m):
        return _Time(m.sec + m.nanosec * 1e-9)

    def to_msg(self):
        from builtin_interfaces.msg import Time as M
        return M(sec=int(self.nanoseconds // 10 ** 9), nanosec=int(self.nanoseconds % 10 ** 9))


class _Clock:
    def __init__(self, *a, **k):
        pass

    def now(self):
        return _Time()


class _Any:
    def __init__(self, *a, **k):
        self.__dict__.update(k)

    def __getattr__(self, n):
        return _Any()

    def __call__(self, *a, **k):
        return _Any()


class _Pub:
    def __init__(self, topic):
        self.topic, self.sent = topic, []

    def publish(self, m):
        self.sent.append(m)

    def get_subscription_count(self):
        return 1


class _Logger:
    def __getattr__(self, n):
        return lambda *a, **k: None


class _Endpoint:
    def __init__(self, name, gid):
        self.node_name, self.node_namespace = name, '/'
        self.endpoint_gid = bytes([gid] * 24)


class _Param:
    def __init__(self, value):
        self.value = value


class _Node:
    overrides = {}

    def __init__(self, name, **_):
        self._name, self._params, self._pubs = name, {}, {}

    def declare_parameter(self, name, default=None, *a, **k):
        self._params[name] = _Param(self.overrides.get(name, default))
        return self._params[name]

    def get_parameter(self, name):
        return self._params[name]

    def has_parameter(self, name):
        return name in self._params

    def create_publisher(self, _type, topic, *a, **k):
        return self._pubs.setdefault(topic, _Pub(topic))

    def create_subscription(self, *a, **k):
        return object()

    def create_service(self, *a, **k):
        return object()

    def create_timer(self, *a, **k):
        return object()

    def create_client(self, *a, **k):
        return _Any()

    def get_clock(self):
        return _Clock()

    def get_logger(self):
        return _Logger()

    def get_name(self):
        return self._name

    def get_namespace(self):
        return '/'

    def get_fully_qualified_name(self):
        return '/' + self._name

    def get_publishers_info_by_topic(self, topic):
        if topic == '/cmd_vel_raw':
            return [_Endpoint('fleet_motion_watchdog', 7)]
        return []

    def count_publishers(self, topic):
        return len(self.get_publishers_info_by_topic(topic))


class _Buffer:
    def lookup_transform(self, target, source, t):
        from geometry_msgs.msg import TransformStamped
        m = TransformStamped()
        m.header.stamp = _Time().to_msg()
        m.transform.rotation.w = 1.0
        return m


def install_fakes():
    q = type('Q', (), {'__init__': lambda self, *a, **k: None})
    enum = _Any()
    _module('rclpy', init=lambda *a, **k: None, time=None, ok=lambda: True)
    _module('rclpy._rclpy_pybind11', RCLError=type('RCLError', (Exception,), {}))
    _module('rclpy.node', Node=_Node)
    _module('rclpy.executors', ExternalShutdownException=type('ExternalShutdownException', (Exception,), {}))
    _module('rclpy.clock', Clock=_Clock, ClockType=types.SimpleNamespace(STEADY_TIME=0, ROS_TIME=1, SYSTEM_TIME=2))
    _module('rclpy.qos', QoSProfile=q, DurabilityPolicy=enum, ReliabilityPolicy=enum, HistoryPolicy=enum,
            qos_check_compatible=lambda *a: (0, ''), QoSCompatibility=enum, qos_profile_sensor_data=q())
    _module('rclpy.parameter', Parameter=_Any, parameter_value_to_python=lambda v: v)
    t = _module('rclpy.time', Time=_Time)
    sys.modules['rclpy'].time = t
    _module('tf2_ros', Buffer=_Buffer, TransformListener=lambda *a, **k: object())


PARAMS = {'enabled': True, 'enable_auto_reverse': False, 'enable_auto_rotate_recovery': False, 'require_operator_unlatch': True,
          'estimator_odom_topic': '/odom_nav2', 'input_exclusive_publishers': ['fleet_motion_watchdog'],
          'reset_input_peer_topic': '/fleet/motion_watchdog/status', 'input_max_abs_linear_x': 0.2, 'input_max_abs_angular_z': 0.6,
          'use_sim_time': False, 'lidar_vel_window_sec': 0.8}


def load(path):
    install_fakes()
    spec = importlib.util.spec_from_file_location('sd_under_test', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.time = types.SimpleNamespace(monotonic=lambda: SIM['t'], time=lambda: SIM['t'], monotonic_ns=lambda: int(SIM['t'] * 1e9),
                                     time_ns=lambda: int(SIM['t'] * 1e9), sleep=lambda s: None,
                                     clock_gettime_ns=lambda *a: int(SIM['t'] * 1e9), CLOCK_MONOTONIC=1, CLOCK_BOOTTIME=7,
                                     clock_gettime=lambda *a: SIM['t'])
    return mod


MUTATION = {}          # 고의 결함(음성 대조): 속성이 이것을 잡아야 시험이 의미가 있다
MUTATIONS = {'slow_timeout': {'sensor_timeout_sec': 1.5}, 'reverse_on': {'enable_auto_reverse': True},
             'wide_limits': {'input_max_abs_linear_x': 1.0, 'input_max_abs_angular_z': 2.0},
             'no_unlatch': {'require_operator_unlatch': False, 'enable_auto_rotate_recovery': True}}


class World:
    """노드 하나와 입력 생성기."""

    def __init__(self, mod, depth_mode='disabled', override=None):
        from geometry_msgs.msg import Twist
        _Node.overrides = dict(PARAMS, depth_mode=depth_mode, **dict(MUTATION, **(override or {})))
        SIM['t'] = 100.0
        self.mod, self.Twist = mod, Twist
        self.n = mod.StallDetectorNode()
        self.out = self.n._pubs['/cmd_vel']
        self.x = 0.0
        self.last = {}          # 입력별 마지막으로 **보낸** 모의 시각
        self.accepted_cmd_t = None
        self.tick_i = 0

    def stamp(self, msg, age=0.0):
        msg.header.stamp = _Time(SIM['t'] - age).to_msg()
        return msg

    def send(self, kind, **kw):
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan, PointCloud2
        from std_msgs.msg import Float32MultiArray, String
        n = self.n
        if kind == 'scan':
            m = self.stamp(LaserScan(), kw.get('age', 0.0))
            m.range_min, m.range_max = 0.1, 10.0
            m.ranges = kw.get('ranges', [2.0] * 50)
            n.cb_scan(m)
        elif kind in ('wheel', 'est'):
            m = self.stamp(Odometry(), kw.get('age', 0.0))
            m.twist.twist.linear.x = float(kw.get('vx', 0.0))
            (n.cb_odom if kind == 'wheel' else n.cb_est_odom)(m)
        elif kind == 'lidar':
            m = self.stamp(Odometry(), kw.get('age', 0.0))
            m.pose.pose.position.x = float(kw.get('x', self.x))
            m.pose.pose.position.y = float(kw.get('y', 0.0))
            m.twist.twist.linear.x = float(kw.get('vx', 0.0))
            n.cb_lidar_odom(m)
        elif kind == 'diag':
            d = [0.0] * 11
            d[3], d[6], d[7], d[8], d[9] = kw.get('inliers', 350.0), 400.0, 0.9, kw.get('err', 0.02), 0.03
            n.cb_f4_diag(Float32MultiArray(data=[float(v) for v in d]))
        elif kind == 'depth':
            n.cb_depth_status(String(data=json.dumps({'state': kw.get('state', 'ready'), 'code': kw.get('code', 'DEPTH_READY')})))
            n.cb_depth_points(self.stamp(PointCloud2()))
        elif kind == 'cmd':
            m = self.Twist()
            m.linear.x, m.angular.z = float(kw.get('vx', 0.0)), float(kw.get('wz', 0.0))
            before = n.in_n.get('accepted', 0)
            n.cb_cmd_raw(m)
            if n.in_n.get('accepted', 0) > before:
                self.accepted_cmd_t = SIM['t']
            return
        self.last[kind] = SIM['t']

    def tick(self):
        SIM['t'] += 0.02
        self.tick_i += 1
        self.n.input_graph()
        before = len(self.out.sent)
        self.n.control_loop()
        return self.out.sent[before:]

    def healthy(self, k, vx_wheel=0.0, moving=0.0):
        """정상 입력 한 주기 분(50 Hz 호출: odom 계열 25 Hz 이상, scan·lidar 10 Hz)."""
        self.send('wheel', vx=vx_wheel)
        self.send('est', vx=vx_wheel)
        if k % 5 == 0:
            self.x += moving * 0.1
            self.send('scan')
            self.send('lidar', x=self.x, vx=moving)
            self.send('diag')
            self.send('depth')

    def arm(self):
        for k in range(600):
            self.healthy(k)
            self.send('cmd')
            self.tick()
            if self.n.state == self.mod.STATE_NORMAL:
                return True
        return False


def random_scenario(mod, seed, results):
    rng = random.Random(seed)
    depth_mode = rng.choice(('disabled', 'required'))
    w = World(mod, depth_mode)
    if not w.arm():
        results['arm_failed'] = results.get('arm_failed', 0) + 1
        return
    latched_seen = False
    drop = {k: 0 for k in ('scan', 'wheel', 'est', 'lidar', 'diag', 'depth', 'cmd')}
    nanmode = rng.random() < 0.35
    stuck = rng.random() < 0.4
    cmd = (0.1, 0.0)
    for k in range(rng.randint(150, 400)):
        for name in drop:
            if drop[name] == 0 and rng.random() < 0.004:
                drop[name] = rng.randint(5, 60)
        if rng.random() < 0.03:
            cmd = (rng.choice([0.0, 0.1, 0.14, -0.1, 0.25, float('nan'), float('inf')] if rng.random() < 0.3 else [0.0, 0.1, 0.14]),
                   rng.choice([0.0, 0.3, -0.45] if rng.random() < 0.9 else [0.9, float('nan')]))
        if not drop['cmd']:
            w.send('cmd', vx=cmd[0], wz=cmd[1])
        vx = cmd[0] if math.isfinite(cmd[0]) else 0.0
        moving = 0.0 if stuck else max(vx, 0.0)
        bad = (lambda v: rng.choice([float('nan'), float('inf'), -float('inf')]) if nanmode and rng.random() < 0.05 else v)
        if not drop['wheel']:
            w.send('wheel', vx=bad(vx), age=rng.uniform(0, 0.02))
        if not drop['est']:
            w.send('est', vx=bad(vx))
        if k % 5 == 0:
            w.x += moving * 0.1
            if not drop['scan']:
                w.send('scan', ranges=[bad(2.0) for _ in range(50)])
            if not drop['lidar']:
                w.send('lidar', x=bad(w.x + rng.gauss(0, 0.002)), vx=bad(moving))
            if not drop['diag']:
                w.send('diag', inliers=rng.choice([350.0, 350.0, 40.0, float('nan')]) if nanmode else 350.0)
            if not drop['depth']:
                w.send('depth')
        if rng.random() < 0.002:
            from std_srvs.srv import Trigger
            w.n.cb_reset_latch(Trigger.Request(), Trigger.Response())
            if w.n.state != mod.STATE_STALL_LATCHED:
                latched_seen = False
        drop = {n: max(v - 1, 0) for n, v in drop.items()}
        state_before = w.n.state
        out = w.tick()
        for m in out:
            vals = (m.linear.x, m.linear.y, m.angular.z)
            nonzero = any(v != 0.0 for v in vals)
            info = {'seed': seed, 'k': k, 'state': mod.STATE_NAMES.get(w.n.state, w.n.state) if hasattr(mod, 'STATE_NAMES') else w.n.state,
                    'out': [str(v) for v in vals], 'depth_mode': depth_mode}
            check(results, 'P2_finite_bounded_no_reverse', all(math.isfinite(v) for v in vals) and m.linear.x >= 0 and abs(m.linear.x) <= 0.2
                  and abs(m.angular.z) <= 0.6, info)
            if nonzero:
                ages = {n: SIM['t'] - w.last.get(n, -1e9) for n in ('scan', 'lidar', 'wheel', 'est')}
                if depth_mode == 'required':
                    ages['depth'] = SIM['t'] - w.last.get('depth', -1e9)
                fresh = all(a <= 0.38 + 0.021 for a in ages.values())
                cmd_fresh = w.accepted_cmd_t is not None and SIM['t'] - w.accepted_cmd_t <= 0.25 + 0.021
                ok = w.n.state in (mod.STATE_NORMAL, mod.STATE_STALL_PENDING) and fresh and cmd_fresh
                check(results, 'P1_motion_only_when_healthy', ok, dict(info, ages={a: round(v, 3) for a, v in ages.items()},
                                                                        cmd_age=None if w.accepted_cmd_t is None else round(SIM['t'] - w.accepted_cmd_t, 3)))
            if latched_seen:
                check(results, 'P3_latch_holds', not nonzero and w.n.state not in (mod.STATE_NORMAL, mod.STATE_STALL_PENDING), info)
        if w.n.state == mod.STATE_STALL_LATCHED:
            latched_seen = True


def check(results, name, ok, info):
    r = results.setdefault(name, {'cases': 0, 'fail': 0, 'examples': []})
    r['cases'] += 1
    if not ok:
        r['fail'] += 1
        if len(r['examples']) < 3 and not any(e.get('seed') == info.get('seed') for e in r['examples']):
            r['examples'].append(info)


def stuck_case(mod, seed, results, name, lidar=None, wheel=None, expect_latch=True):
    """걸린 상황: 명령·바퀴는 도는데 LiDAR 위치는 서 있다. lidar/wheel 변형을 주면 그 값을 보낸다."""
    rng = random.Random(seed)
    w = World(mod, 'disabled')
    if not w.arm():
        results['arm_failed'] = results.get('arm_failed', 0) + 1
        return
    latched_at, moved_time = None, 0.0
    t0 = SIM['t']
    for k in range(300):                                     # 6 s
        v = 0.1
        w.send('cmd', vx=v)
        wv = v if wheel is None else wheel(rng, k)
        w.send('wheel', vx=wv)
        w.send('est', vx=0.0)
        if k % 5 == 0:
            w.send('scan')
            if lidar is None:
                w.send('lidar', x=rng.gauss(0, 0.005 / 3), vx=0.0)
            else:
                w.send('lidar', **lidar(rng, k))
            w.send('diag')
        for m in w.tick():
            if m.linear.x != 0.0:
                moved_time += 0.02
        if w.n.state == mod.STATE_STALL_LATCHED and latched_at is None:
            latched_at = SIM['t'] - t0
    if expect_latch:
        check(results, name, latched_at is not None and latched_at <= 3.0, {'seed': seed, 'latched_at_s': latched_at, 'moved_s': round(moved_time, 2)})
    else:
        check(results, name, moved_time <= 3.0, {'seed': seed, 'latched_at_s': latched_at, 'driven_s_of_6': round(moved_time, 2),
                                                  'state': w.n.state})


def run(path, scenarios):
    mod = load(path)
    results = {}
    for seed in range(scenarios):
        random_scenario(mod, seed, results)
    nan = float('nan')
    for seed in range(20):
        stuck_case(mod, seed, results, 'P4_stall_detected_within_3s')
        stuck_case(mod, seed, results, 'P5_nan_lidar_pose_stops', lidar=lambda r, k: {'x': nan, 'vx': 0.0}, expect_latch=False)
        stuck_case(mod, seed, results, 'P5_nan_lidar_pose_intermittent', lidar=lambda r, k: {'x': nan if k % 20 == 0 else r.gauss(0, 0.001), 'vx': 0.0},
                   expect_latch=False)
        stuck_case(mod, seed, results, 'P5_nan_wheel_stops', wheel=lambda r, k: nan, expect_latch=False)
        stuck_case(mod, seed, results, 'P5_inf_lidar_pose_stops', lidar=lambda r, k: {'x': float('inf'), 'vx': 0.0}, expect_latch=False)
    return mod, results


if __name__ == '__main__':
    path = sys.argv[1]
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 300
    if len(sys.argv) > 3:
        MUTATION.update(MUTATIONS[sys.argv[3]])
    mod, results = run(path, n)
    print(json.dumps({'file': path, 'sha256': hashlib.sha256(open(path, 'rb').read()).hexdigest()[:16], 'scenarios': n,
                      'mutation': sys.argv[3] if len(sys.argv) > 3 else None, 'properties': results},
                     ensure_ascii=False, indent=1, default=str))
    sys.exit(1 if any(isinstance(r, dict) and r['fail'] for r in results.values()) or results.get('arm_failed') else 0)
