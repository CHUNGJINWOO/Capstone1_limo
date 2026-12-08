"""[v6s2] 추가 감지·상태 표시의 단위 시험. 전용 netns에서 ROS source 뒤 실행(ROS 통신 없음)."""
import math
import sys
import time
import unittest
from pathlib import Path

import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import rig as R  # noqa: E402

NEW = R.module(R.NEW, 'stall_new')
BASE = R.module(R.BASE, 'stall_base')
import stall_motion as M  # noqa: E402
sys.path.insert(0, str(R.ROOT / 'integ/field'))
import stall_site_check as S  # noqa: E402

DT = 0.1


def rows(seconds, *, cmd=0.1, cwz=0.0, speed=0.1, noise=0.0, wheel='cmd', gz='cwz', yaw_ratio=1.0, warm=2.0, seed=1, hz=10):
    """정지 warm초(명령 0) 뒤 seconds초 명령. speed: LiDAR가 보는 실제 속도. gz: 'cwz'면 yaw_ratio×명령 + 작은 잡음."""
    rng = np.random.default_rng(seed)
    out, x = [], 0.0
    step = 1.0 / hz
    for k in range(int((warm + seconds) * hz)):
        t = 100.0 + k * step
        on = t >= 100.0 + warm - 1e-9
        v = speed if on else 0.0
        x += v * step
        c, w = (cmd, cwz) if on else (0.0, 0.0)
        g = None if gz is None else (yaw_ratio * w + rng.normal(0, 0.01) if gz == 'cwz' else float(gz))
        out.append(dict(t=t, x=x + rng.normal(0, noise), y=rng.normal(0, noise), cmd=c, cwz=w,
                        wheel=c if wheel == 'cmd' else wheel, wwz=w if wheel == 'cmd' else 0.0, gz=g))
    return out


def room_scan(front=True):
    s = LaserScan(range_min=0.1, range_max=12.0, angle_min=-1.9198621771937625, angle_max=1.9198621771937625)
    n = 248
    s.angle_increment = (s.angle_max - s.angle_min) / (n - 1)
    a = s.angle_min + s.angle_increment * np.arange(n)
    side = 0.9 / np.maximum(np.abs(np.sin(a)), 1e-6)
    ahead = np.where(np.cos(a) > 0, 2.0 / np.maximum(np.cos(a), 1e-6), np.inf)
    r = np.minimum(side, ahead) if front else side
    s.ranges = [float(v) if v < 12.0 else float('inf') for v in r]
    return s


class Pure(unittest.TestCase):
    def test_forward_information_matches_loop_version(self):
        for seed, front in ((1, True), (2, False)):
            s = room_scan(front)
            r = np.array(s.ranges) + np.random.default_rng(seed).normal(0, 0.003, len(s.ranges))
            args = (r, s.angle_min, s.angle_increment, s.range_min, s.range_max)
            want = S.forward_information(*args)
            got = M.forward_information(*args)
            self.assertAlmostEqual(got, want[0], delta=0.005)
        self.assertGreater(M.forward_information(np.array(room_scan(True).ranges), -1.9198621771937625, room_scan().angle_increment, 0.1, 12.0), 0.05)
        self.assertLess(M.forward_information(np.array(room_scan(False).ranges), -1.9198621771937625, room_scan().angle_increment, 0.1, 12.0), 0.01)

    def test_parameters_rejected(self):
        for kw in (dict(displacement_window=0.5), dict(displacement_window=4.0), dict(rotation_ratio=0.8), dict(rotation_ratio=-0.1)):
            with self.assertRaises(ValueError):
                M.MotionJudge(**kw)


class Node(unittest.TestCase):
    def run_node(self, mod, data, scan=None, stop=True, **params):
        g = R.Rig(mod, scan=scan, **params)
        try:
            return g.run(data, stop_on_latch=stop)
        finally:
            g.close()

    def test_defaults_behave_like_v6h(self):
        for kw in (dict(speed=0.0, noise=0.0), dict(speed=0.0, noise=0.005), dict(speed=0.1, noise=0.004), dict(cmd=0.0, cwz=0.3, speed=0.0, yaw_ratio=0.0)):
            data = rows(8.0, **kw)
            a, b = self.run_node(BASE, data), self.run_node(NEW, data)
            self.assertEqual(a[0], b[0], kw)
            self.assertEqual(a[1], b[1], kw)

    def test_displacement_detects_noisy_stall_that_v6h_misses(self):
        data = rows(8.0, speed=0.0, noise=0.008, seed=3)
        self.assertIsNone(self.run_node(BASE, data)[0])
        t = self.run_node(NEW, data, stall_displacement_window_sec=1.5)[0]
        self.assertIsNotNone(t)
        self.assertTrue(1.4 <= t - 102.0 <= 2.2, t - 102.0)

    def test_displacement_catches_stopped_wheels(self):
        data = rows(8.0, speed=0.0, wheel=0.0)
        self.assertIsNone(self.run_node(NEW, data)[0])
        self.assertIsNotNone(self.run_node(NEW, data, stall_displacement_window_sec=1.5)[0])

    def test_displacement_no_latch_on_real_motion_and_restart(self):
        for speed, cmd, noise in ((0.1, 0.1, 0.008), (0.06, 0.08, 0.004), (0.14, 0.14, 0.008)):
            for seed in range(5):
                data = rows(8.0, speed=speed, cmd=cmd, noise=noise, seed=seed)
                self.assertIsNone(self.run_node(NEW, data, stall_displacement_window_sec=1.5)[0], (speed, seed))

    def test_displacement_ignores_low_command(self):
        data = rows(8.0, cmd=0.05, speed=0.0)
        self.assertIsNone(self.run_node(NEW, data, stall_displacement_window_sec=1.5)[0])

    def test_rotation_stall(self):
        data = rows(8.0, cmd=0.0, cwz=0.35, speed=0.0, yaw_ratio=0.0)
        self.assertIsNone(self.run_node(NEW, data)[0])
        t = self.run_node(NEW, data, stall_rotation_ratio=0.3)[0]
        self.assertTrue(t is not None and 1.45 <= t - 102.0 <= 2.0, t)
        stopped = rows(8.0, cmd=0.0, cwz=0.35, speed=0.0, wheel=0.0, yaw_ratio=0.0)       # 모터 정지 형태
        self.assertIsNotNone(self.run_node(NEW, stopped, stall_rotation_ratio=0.3)[0])

    def test_rotation_following_gyro_no_latch(self):
        for ratio in (0.9, 0.5, 0.4):
            data = rows(8.0, cmd=0.0, cwz=-0.35, speed=0.0, yaw_ratio=ratio, hz=50)
            self.assertIsNone(self.run_node(NEW, data, stall_rotation_ratio=0.3)[0], ratio)

    def test_rotation_direction_change_restarts_timer(self):
        data = []
        for k, part in enumerate((0.35, -0.35, 0.35, -0.35, 0.35, -0.35)):
            chunk = rows(1.0, cmd=0.0, cwz=part, speed=0.0, yaw_ratio=0.0, warm=0.0)
            for r in chunk:
                r['t'] += 2.0 + k * 1.0
            data += chunk
        warm = rows(0.0, warm=2.0, cmd=0.0)
        self.assertIsNone(self.run_node(NEW, warm + data, stall_rotation_ratio=0.3)[0])

    def test_imu_missing_during_rotation_is_failsafe_not_motion(self):
        data = rows(5.0, cmd=0.0, cwz=0.35, speed=0.0, gz=None)
        latched, seen, _ = self.run_node(NEW, data, stall_rotation_ratio=0.3)
        self.assertIsNone(latched)
        self.assertNotIn(NEW.STATE_NORMAL, seen)                       # 준비 조건에 imu가 있어 무장하지 않는다
        data = rows(5.0, cmd=0.0, cwz=0.35, speed=0.0, yaw_ratio=0.9)
        for r in data:
            if r['t'] >= 103.0:
                r['gz'] = None                                         # 회전 중 IMU 끊김
        _, seen, _ = self.run_node(NEW, data, stop=False, stall_rotation_ratio=0.3)
        self.assertIn(NEW.STATE_FAILSAFE_SENSOR_TIMEOUT, seen)

    def labels(self, data, scan=None, **kw):
        return self.run_node(NEW, data, scan=scan, stop=False, stall_assessment=True, **kw)[2]

    def test_assessment_labels(self):
        names = lambda ls: {l for _, l, _ in ls}
        good = self.labels(rows(5.0, speed=0.1), scan=room_scan(True), stall_displacement_window_sec=1.5)
        self.assertEqual(good[-1][1], 'normal', good)
        stuck = self.labels(rows(5.0, speed=0.0), scan=room_scan(True), stall_displacement_window_sec=1.5)
        self.assertTrue({'suspect_forward', 'stall_latched'} <= names(stuck), stuck)
        corridor = self.labels(rows(5.0, speed=0.0), scan=room_scan(False))
        self.assertTrue(any(l == 'uncertain' and 'low_forward_observability' in why for _, l, why in corridor), corridor)
        pushed = self.labels(rows(5.0, cmd=0.0, speed=0.1), scan=room_scan(True))
        self.assertTrue(any('motion_without_command' in why for _, _, why in pushed), pushed)
        slip = self.labels(rows(5.0, cmd=0.1, speed=0.1, wheel=0.0), scan=room_scan(True))
        self.assertTrue(any('wheel_lidar_disagree' in why for _, _, why in slip), slip)

    def test_assessment_does_not_change_actions(self):
        for kw in (dict(speed=0.0, noise=0.005), dict(speed=0.1, noise=0.004)):
            data = rows(6.0, **kw)
            self.assertEqual(self.run_node(NEW, data)[:2], self.run_node(NEW, data, scan=room_scan(False), stall_assessment=True)[:2])

    def test_reset_clears_timer_and_relatch_needs_full_window(self):
        from std_srvs.srv import Trigger
        g = R.Rig(NEW, stall_displacement_window_sec=1.5)
        try:
            self.assertIsNotNone(g.run(rows(4.0, speed=0.0))[0])
            t0 = g.t
            zero = rows(0.0, warm=3.0, cmd=0.0)
            for r in zero:
                r['t'] += t0 - 100.0 + 0.1
            g.run(zero, stop_on_latch=False)
            self.assertEqual(g.node.state, NEW.STATE_STALL_LATCHED)             # 명령 0만으로는 풀리지 않는다
            time.sleep(g.node.reset_quiet + 0.1)                                # 해제 조건의 '움직임 없던 시간'은 실제 시계를 쓴다
            resp = g.node.cb_reset_latch(Trigger.Request(), Trigger.Response())
            self.assertTrue(resp.success, resp.message)
            self.assertIsNone(g.node.judge.fwd_since)
            t1 = g.t
            again = rows(6.0, speed=0.0, warm=2.0)
            for r in again:
                r['t'] += t1 - 100.0 + 0.1
            latched = g.run(again)[0]
            self.assertIsNotNone(latched)
            self.assertGreaterEqual(latched - (again[0]['t'] + 2.0), 1.45)      # 새 명령부터 창 전체가 지나야 다시 확정
        finally:
            g.close()


if __name__ == '__main__':
    rclpy.init()
    result = unittest.main(exit=False, verbosity=2)
    rclpy.shutdown()
    sys.exit(0 if result.result.wasSuccessful() else 1)
