import copy
import math
from types import SimpleNamespace
import unittest

import numpy as np

from c1_guard.geometry import TAU, Trial, Window, assess, prepare_scan, sweep
from c1_guard.protocol import FreshInput, MS, evidence_usable


TRIAL = Trial()
LASER = (0.103, 0.0, 0.0)
STOP = Window(0.0, 0.0, 0.0, 0.0)
FRONT = Window(0.15, 0.15, 0.0, 0.0)
BACK = Window(-0.15, -0.15, 0.0, 0.0)
TURN = Window(0.0, 0.0, 0.5, 0.5)
ARC = Window(0.15, 0.15, 0.5, 0.5)
STEP = TAU / 720


def scenery(point=None, missing_angle=None, fill=4.0, angle_min=-math.pi, n=720, laser=LASER):
    values = np.full(n, fill)
    if point is not None:
        x, y = point[0] - laser[0], point[1] - laser[1]
        relative = (math.atan2(y, x) - laser[2] - angle_min) % TAU
        values[int(round(relative / STEP)) % n] = math.hypot(x, y)
    if missing_angle is not None:
        index = int(round(((missing_angle - angle_min) % TAU) / STEP)) % n
        values[index] = np.nan
    return prepare_scan(values, angle_min, angle_min + STEP * (n - 1), STEP, 0.01, 10.0, TRIAL)


class GeometryTests(unittest.TestCase):
    def check(self, rays, window, v=0.0, w=0.0, laser=LASER):
        return assess(rays, laser, window, v, w, TRIAL)

    def test_clear_straight_reverse_turn_curve(self):
        for window in (STOP, FRONT, BACK, TURN, ARC):
            with self.subTest(window=window):
                self.assertEqual(self.check(scenery(), window), "CLEAR")

    def test_front_and_rear_stop(self):
        self.assertEqual(self.check(scenery((0.33, 0.0)), FRONT), "OBSTACLE")
        self.assertEqual(self.check(scenery((-0.33, 0.0)), BACK), "OBSTACLE")
        self.assertEqual(self.check(scenery((-0.33, 0.0)), FRONT), "CLEAR")

    def test_actual_wheel_motion_matters_with_zero_target(self):
        self.assertEqual(self.check(scenery((0.33, 0.0)), STOP, 0.15), "OBSTACLE")

    def test_rotation_corner_and_curve(self):
        self.assertEqual(self.check(scenery((0.18, 0.255)), TURN), "OBSTACLE")
        self.assertEqual(self.check(scenery((0.18, 0.255)), STOP), "CLEAR")
        self.assertEqual(self.check(scenery((0.28, 0.27)), ARC), "OBSTACLE")
        self.assertEqual(self.check(scenery((0.28, 0.27)), FRONT), "CLEAR")

    def test_laser_origin_yaw_and_mount_error(self):
        offset = (0.103, 0.04, 1.35)
        self.assertEqual(self.check(scenery((0.33, 0.0), laser=offset), FRONT, laser=offset), "OBSTACLE")
        self.assertEqual(self.check(scenery(), FRONT, laser=(0.5, 0.0, 0.0)), "TF_INVALID")

    def test_blind_angle_and_partial_scan(self):
        self.assertEqual(self.check(scenery(angle_min=-1.92, n=441), FRONT), "COVERAGE_UNKNOWN")
        self.assertEqual(self.check(scenery(missing_angle=math.pi / 2), TURN), "COVERAGE_UNKNOWN")
        self.assertEqual(self.check(scenery(missing_angle=math.pi / 2, point=(0.33, 0.0)), FRONT), "OBSTACLE")

    def test_invalid_range_never_clears(self):
        for invalid in (0, math.nan, math.inf, -math.inf, -0.1, 10.0, 11.0, 0.001):
            with self.subTest(invalid=invalid):
                self.assertEqual(self.check(scenery(fill=invalid), FRONT), "SCAN_INVALID")

    def test_invalid_scan_metadata(self):
        for values, delta, maximum in (([], STEP, 0.0), ([3] * 720, 0.0, 2.0),
                                        ([3] * 720, math.nan, 2.0), ([3] * 5000, STEP, math.pi),
                                        ([3] * 720, STEP, 0.0)):
            with self.subTest(length=len(values), delta=delta):
                self.assertIsNone(prepare_scan(values, -math.pi, maximum, delta, 0.01, 10.0, TRIAL))

    def test_reverse_scan_order_and_360_duplicate(self):
        ranges = np.full(721, 4.0)
        rays = prepare_scan(ranges, math.pi, -math.pi, -STEP, 0.01, 10.0, TRIAL)
        self.assertEqual(self.check(rays, ARC), "CLEAR")
        ranges[0] = 0.0
        rays = prepare_scan(ranges, math.pi, -math.pi, -STEP, 0.01, 10.0, TRIAL)
        self.assertEqual(self.check(rays, ARC), "COVERAGE_UNKNOWN")

    def test_float32_metadata_at_360_degree_seam(self):
        angles = np.asarray((-math.pi, math.pi - STEP, STEP), dtype=np.float32)
        rays = prepare_scan(np.full(720, 4.0), *angles, 0.01, 10.0, TRIAL)
        self.assertEqual(len(rays.angles), 720)
        self.assertEqual(self.check(rays, FRONT), "CLEAR")

    def test_unobservable_near_range_and_occlusion(self):
        rays = prepare_scan(np.full(720, 4.0), -math.pi, math.pi - STEP, STEP, 0.10, 10.0, TRIAL)
        self.assertEqual(self.check(rays, FRONT), "COVERAGE_UNKNOWN")
        self.assertEqual(self.check(scenery((0.17, 0.0)), FRONT), "OBSTACLE")

    def test_sampled_trajectories_stay_inside_continuous_envelope(self):
        rng = np.random.default_rng(17)
        for _ in range(45):
            v0, w0 = rng.uniform(-0.15, 0.15), rng.uniform(-0.5, 0.5)
            target_v, target_w = rng.uniform(-0.15, 0.15), rng.uniform(-0.5, 0.5)
            v_rate, w_rate = rng.uniform(0.35, 0.70), rng.uniform(1.2, 2.4)
            body, boxes = sweep(Window(target_v, target_v, target_w, target_w), v0, w0, TRIAL)
            x = y = yaw = 0.0
            dt = 0.003
            elapsed = 0.0
            for box in boxes:
                for _ in range(round(TRIAL.step / dt)):
                    if elapsed < TRIAL.reaction:
                        weight = elapsed / TRIAL.reaction
                        v, w = v0 + (target_v - v0) * weight, w0 + (target_w - w0) * weight
                    else:
                        braking = elapsed - TRIAL.reaction
                        v = math.copysign(max(0, abs(target_v) - v_rate * braking), target_v)
                        w = math.copysign(max(0, abs(target_w) - w_rate * braking), target_w)
                    x, y = x + v * dt * math.cos(yaw), y + v * dt * math.sin(yaw)
                    yaw += w * dt
                    elapsed += dt
                    for px, py in ((-body.half_x, -body.half_y), (-body.half_x, body.half_y),
                                   (body.half_x, -body.half_y), (body.half_x, body.half_y)):
                        dx = x + math.cos(yaw) * px - math.sin(yaw) * py - box.x
                        dy = y + math.sin(yaw) * px + math.cos(yaw) * py - box.y
                        self.assertLessEqual(abs(math.cos(box.yaw) * dx + math.sin(box.yaw) * dy), box.half_x)
                        self.assertLessEqual(abs(-math.sin(box.yaw) * dx + math.cos(box.yaw) * dy), box.half_y)


class ProtocolTests(unittest.TestCase):
    def test_freshness_checks_source_and_steady_separately(self):
        state = FreshInput()
        state.update("scan", 1000 * MS, 1100 * MS, 10_000 * MS, 250 * MS)
        self.assertEqual(state.deadline(1100 * MS, 10_000 * MS, 250 * MS), 10_145 * MS)
        self.assertLess(state.deadline(1100 * MS, 10_260 * MS, 250 * MS), 10_260 * MS)
        self.assertEqual(state.deadline(900 * MS, 10_001 * MS, 250 * MS), 0)
        state.update("replay", 1000 * MS, 1101 * MS, 10_003 * MS, 250 * MS)
        self.assertEqual(state.deadline(1101 * MS, 10_003 * MS, 250 * MS), 0)
        state.update("future", 1200 * MS, 1101 * MS, 10_003 * MS, 250 * MS)
        self.assertIsNone(state.data)
        state.update("old", 1001 * MS, 1400 * MS, 10_003 * MS, 250 * MS)
        self.assertIsNone(state.data)

    def test_old_evidence_cannot_release_a_restarted_or_reapproved_gate(self):
        request = SimpleNamespace(gate_boot=1, motion_epoch=2, request_id=7, issued_steady_ns=100 * MS,
                                  min_linear=0.1, max_linear=0.15, min_angular=0.0, max_angular=0.5)
        result = SimpleNamespace(reason="CLEAR", guard_boot=3, gate_boot=1, motion_epoch=2, request_id=7,
                                 request_steady_ns=100 * MS, valid_until_steady_ns=150 * MS,
                                 scan_stamp_ns=80 * MS, odom_stamp_ns=99 * MS)
        state = dict(gate_boot=1, epoch=2, guard_boot=3, now=130 * MS, v=0.12, w=0.3)
        self.assertTrue(evidence_usable(result, request, **state))
        for change in (dict(gate_boot=4), dict(epoch=4), dict(guard_boot=4), dict(v=-0.1),
                       dict(w=0.6), dict(now=150 * MS), dict(now=99 * MS), dict(v=math.nan)):
            self.assertFalse(evidence_usable(result, request, **(state | change)))
        for field, value in (("reason", "OBSTACLE"), ("request_id", 6), ("request_steady_ns", 99 * MS),
                             ("scan_stamp_ns", 0), ("valid_until_steady_ns", 211 * MS)):
            old = copy.copy(result)
            setattr(old, field, value)
            self.assertFalse(evidence_usable(old, request, **state))
        self.assertFalse(evidence_usable(None, request, **state))


if __name__ == "__main__":
    unittest.main()
