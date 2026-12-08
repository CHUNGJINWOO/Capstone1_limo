"""[12-01] 실제 stall_detector 노드 코드(기준본과 후보)에 같은 입력을 넣어 STALL 확정까지를 비교한다. ROS 통신 없음(콜백 직접 호출).

기준본 = candidate/safety/stall_detector_node.py, 후보 = 이 폴더의 candidate/stall_detector_node.py.
  disabled : 후보를 lidar_vel_window_sec=0(기본)으로 — 기준본과 같아야 한다
  window   : 후보를 0.8로
시계는 가짜(수신 시각 = rosbag 기록 시각)이고 control_loop를 50 Hz로 직접 부른다. depth_mode=disabled(LiDAR·바퀴 판정만 본다).
사용(전용 netns, ROS source 뒤): python3 -s -B replay_nodes.py --assume-stationary <bag> ... --static <bag> ... --moving <bag> ...
"""
import argparse
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan

HERE = Path(__file__).resolve().parent
GAP = 0.35        # 노드의 센서 시한(0.38 s)보다 짧은 간격으로 이어진 구간만 쓴다(시한 고장이 나면 STALL이 평가되지 않아 시험이 무효)
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'field'))
import eval_window as E  # noqa: E402


def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


BASE = module(HERE.parents[1] / 'candidate/safety/stall_detector_node.py', 'stall_base')
CAND = module(HERE / 'candidate/stall_detector_node.py', 'stall_cand')
VARIANTS = (('기준본', BASE, None), ('후보 끔(0)', CAND, 0.0), ('후보 0.8 s', CAND, 0.8))


class Rig:
    """노드 하나 + 가짜 시계. 입력: 위치 표본(lidar odom), 바퀴 속도, 명령 속도."""

    def __init__(self, mod, window):
        over = [Parameter('depth_mode', value='disabled'), Parameter('require_operator_unlatch', value=True)]
        if window is not None:
            over.append(Parameter('lidar_vel_window_sec', value=window))
        self.mod = mod
        self.node = mod.StallDetectorNode(parameter_overrides=over) if 'parameter_overrides' in mod.StallDetectorNode.__init__.__code__.co_varnames \
            else self._build(mod, over)
        self.t = 100.0
        self.node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(self.t * 1e9), to_msg=lambda: LaserScan().header.stamp))

    @staticmethod
    def _build(mod, over):
        original = mod.Node.__init__

        def init(node, name, *a, **k):
            original(node, name, parameter_overrides=over)
        mod.Node.__init__ = init
        try:
            return mod.StallDetectorNode()
        finally:
            mod.Node.__init__ = original

    def lidar(self, x, y):
        m = Odometry()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        self.node.cb_lidar_odom(m)

    def other(self, cmd, wheel):
        c = Twist()
        c.linear.x = cmd
        self.node.cb_cmd_raw(c)
        o = Odometry()
        o.twist.twist.linear.x = wheel
        self.node.cb_odom(o)
        s = LaserScan(range_min=0.1, range_max=12.0, angle_min=-1.0, angle_max=1.0, angle_increment=0.1)
        s.ranges = [2.0] * 21
        self.node.cb_scan(s)

    def run(self, samples):
        """samples: [(t, x, y, cmd, wheel)] 시간순. STALL_LATCHED가 처음 된 시각(없으면 None)과 상태 기록."""
        k, latched, seen = 0, None, set()
        self.t = samples[0][0]
        while k < len(samples):
            while k < len(samples) and samples[k][0] <= self.t:
                t, x, y, cmd, wheel = samples[k]
                self.lidar(x, y)
                self.other(cmd, wheel)
                k += 1
            self.node.control_loop()
            seen.add(self.node.state)
            if self.node.state == self.mod.STATE_STALL_LATCHED:
                latched = self.t
                break
            self.t += 0.02
        return latched, seen

    def close(self):
        self.node.destroy_node()


def scenario(moving_piece, still_piece, warm=2.0):
    """정지 2 s(명령 0) → 실차 이동 기록(명령·바퀴 0.14) → 걸림(위치는 실차 정지 잡음, 명령·바퀴 0.14)."""
    out, t = [], 100.0
    x0, y0 = moving_piece[0][1], moving_piece[0][2]
    for _ in range(int(warm * 10)):
        out.append((t, x0, y0, 0.0, 0.0))
        t += 0.1
    base = moving_piece[0][0]
    for row in moving_piece:
        out.append((t + row[0] - base, row[1], row[2], 0.14, 0.14))
    t, (xe, ye) = out[-1][0] + 0.1, out[-1][1:3]
    onset, base = t, still_piece[0][0]
    for row in still_piece:
        out.append((t + row[0] - base, xe + row[1] - still_piece[0][1], ye + row[2] - still_piece[0][2], 0.14, 0.14))
    return out, onset


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--static', nargs='*', default=[])
    ap.add_argument('--assume-stationary', nargs='*', default=[])
    ap.add_argument('--moving', nargs='*', default=[])
    ap.add_argument('--cases', type=int, default=120)
    a = ap.parse_args()
    still, moving = [], []
    for path in a.assume_stationary:
        track, _ = E.load(path)
        still.append((track, [True] * len(track)))
    for path in dict.fromkeys(a.static + a.moving):
        try:
            track, wheel = E.load(path)
        except RuntimeError:
            print('OPEN_FAILED', path)
            continue
        if not track or not wheel:
            continue
        if path in a.static:
            still.append((track, E.wheel_mask(track, wheel, lambda v, w: abs(v) < 0.005 and abs(w) < 0.01)))
        if path in a.moving:
            moving.append((track, E.wheel_mask(track, wheel, lambda v, w: abs(v) >= 0.06)))
    pm = [[t[i] for i in seg][k:k + 30] for t, m in moving for seg in E.segments(m, [r[0] for r in t], GAP) for k in range(0, max(len(seg) - 30, 0), 20)]
    ps = [[t[i] for i in seg][k:k + 80] for t, m in still for seg in E.segments(m, [r[0] for r in t], GAP) for k in range(0, max(len(seg) - 80, 0), 160)]
    long_moving = [[t[i] for i in seg] for t, m in moving for seg in E.segments(m, [r[0] for r in t], GAP) if len(seg) >= 30]
    print('조각: 이동 %d, 정지 %d, 이동 연속 구간(>=3 s) %d' % (len(pm), len(ps), len(long_moving)))
    rng = np.random.default_rng(2)
    pairs = [(pm[rng.integers(len(pm))], ps[rng.integers(len(ps))]) for _ in range(a.cases)]
    rclpy.init()
    results = {}
    print('[걸림 모사] 변형 | 모사 | 걸림 전 래치 | 5 s 미감지 | 지연 p50/p95/최대')
    for label, mod, window in VARIANTS:
        delays, early, invalid = [], 0, 0
        for m, s in pairs:
            samples, onset = scenario(m, s)
            rig = Rig(mod, window)
            latched, seen = rig.run(samples)
            assert 0 in seen, 'NORMAL 상태에 들어가지 못함(시험 무효): %s' % seen
            invalid += bool(seen & {mod.STATE_FAILSAFE_SENSOR_TIMEOUT, mod.STATE_FAILSAFE_ICP_DEGRADED})
            rig.close()
            if latched is not None and latched < onset:
                early += 1
                delays.append(None)
            else:
                delays.append(None if latched is None or latched - onset > 5.0 else latched - onset)
        results[label] = delays
        assert invalid == 0, '센서 시한 고장이 난 모사 %d개(시험 무효)' % invalid
        hit = np.array([d for d in delays if d is not None])
        print('  %-12s | %4d | %3d | %5.1f%% | %s' % (label, len(delays), early, 100 * (1 - len(hit) / len(delays)),
              '%.2f/%.2f/%.2f' % (np.median(hit), np.percentile(hit, 95), hit.max()) if hit.size else '-'), flush=True)
    later = sum(1 for b, c in zip(results['기준본'], results['후보 0.8 s']) if b is not None and (c is None or c > b + 0.021))
    print('후보가 기준본보다 늦거나 놓친 모사: %d' % later)
    print('기준본 = 후보 끔: %s' % (results['기준본'] == results['후보 끔(0)']))
    print('[이동 구간] 변형 | 구간 | 총 길이[s] | STALL 래치')
    for label, mod, window in VARIANTS:
        latches, total, invalid = 0, 0.0, 0
        for seg in long_moving:
            x0, y0, t0 = seg[0][1], seg[0][2], seg[0][0]
            samples = [(100 + k * 0.1, x0, y0, 0.0, 0.0) for k in range(20)]
            samples += [(102.0 + r[0] - t0, r[1], r[2], 0.14, 0.14) for r in seg]
            rig = Rig(mod, window)
            latched, seen = rig.run(samples)
            assert 0 in seen
            invalid += bool(seen & {mod.STATE_FAILSAFE_SENSOR_TIMEOUT, mod.STATE_FAILSAFE_ICP_DEGRADED})
            rig.close()
            latches += latched is not None
            total += seg[-1][0] - t0
        print('  %-12s | %3d | %6.1f | %d (센서 시한 고장 구간 %d)' % (label, len(long_moving), total, latches, invalid), flush=True)
        assert invalid == 0
    rclpy.shutdown()


if __name__ == '__main__':
    main()
