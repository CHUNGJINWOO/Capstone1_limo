#!/usr/bin/env python3
"""[C06 후보] 'adaptive' 단위 시험. python3 -s -B test_ekf_adaptive.py (ROS 불필요)."""
import unittest

import ekf_adapter_core as core

S = 1_000_000_000


def run(mode, seconds, wheel, icp, info=0.2, t0=100.0, adapter=None, drop=()):
    """50 Hz 바퀴, 10 Hz ICP. 반환 (adapter, [(t, 바퀴 var, ICP var, slip)])."""
    a = adapter or core.Adapter(mode)
    out, wv = [], None
    for k in range(int(seconds * 50)):
        t = t0 + k * 0.02
        ns = int(round(t * S))
        v = a.wheel(ns, ns, t, wheel(t - t0), 0.0)
        wv = v['var_vx'] if v else wv
        if k % 5 == 0 and not any(lo <= t - t0 < hi for lo, hi in drop):
            a.scan(ns, info)
            i = a.icp(ns, ns, t, icp(t - t0), 0.0, 0.0)
            out.append((t - t0, wv, i['var_vx'], a.slip))
    return a, out


class Adaptive(unittest.TestCase):
    def test_full_mode_unchanged_by_mismatch(self):
        a, out = run('full', 4, lambda t: 0.14, lambda t: 0.0)
        self.assertEqual({r[1] for r in out}, {core.WHEEL_VAR['vx']})
        self.assertFalse(a.slip)
        self.assertEqual(a.uncertainty(), [])

    def test_agreement_stays_normal(self):
        a, out = run('adaptive', 5, lambda t: 0.14, lambda t: 0.12)
        self.assertEqual({r[1] for r in out}, {core.WHEEL_VAR['vx']})
        self.assertEqual(a.uncertainty(), [])

    def test_slip_flags_and_inflates_then_persist(self):
        a, out = run('adaptive', 4, lambda t: 0.14, lambda t: 0.0)
        first = next(t for t, wv, iv, s in out if s)
        self.assertLessEqual(first, 0.6)
        self.assertEqual(out[-1][1], core.SLIP_WHEEL_VAR_VX)
        self.assertEqual(a.uncertainty(), ['WHEEL_ICP_MISMATCH', 'WHEEL_ICP_MISMATCH_PERSIST'])

    def test_slip_clears_when_agreeing(self):
        a, _ = run('adaptive', 3, lambda t: 0.14, lambda t: 0.0)
        a, out = run('adaptive', 3, lambda t: 0.14, lambda t: 0.14, t0=103.0, adapter=a)
        self.assertFalse(a.slip)
        self.assertEqual(out[-1][1], core.WHEEL_VAR['vx'])

    def test_degenerate_never_flags_and_reports(self):
        a, out = run('adaptive', 4, lambda t: 0.14, lambda t: 0.0, info=0.001)
        self.assertFalse(any(r[3] for r in out))
        self.assertEqual(out[-1][2], core.DEGENERATE_VX_VAR)
        self.assertEqual(a.uncertainty(), ['ICP_FORWARD_UNOBSERVABLE'])

    def test_partial_slip_below_threshold_not_detected(self):
        a, out = run('adaptive', 4, lambda t: 0.14, lambda t: 0.07)
        self.assertFalse(any(r[3] for r in out))                 # 알려진 한계

    def test_gap_resets(self):
        a, out = run('adaptive', 4, lambda t: 0.14, lambda t: 0.0, drop=((2.0, 2.6),))
        after = [r for r in out if r[0] >= 2.55]                # 공백 뒤 첫 표본
        self.assertFalse(after[0][3])

    def test_health_ok_not_changed_by_mismatch(self):
        a, _ = run('adaptive', 2, lambda t: 0.14, lambda t: 0.0)
        ns = int(101.98 * S)
        a.imu(ns, ns, 101.98, 0.0)
        self.assertEqual(a.health(101.99), (True, []))

    def test_reverse_wheel_and_static_wheel(self):
        a, out = run('adaptive', 3, lambda t: -0.14, lambda t: 0.0)
        self.assertTrue(a.slip)
        a, out = run('adaptive', 3, lambda t: 0.0, lambda t: 0.14)
        self.assertFalse(a.slip)                                  # ICP가 더 큰 경우는 다루지 않음


if __name__ == '__main__':
    unittest.main()
