"""[Claude-06 12-04] 저장소 `test_localization_initial_pose.py`(원본 수정 없음)를 통합 후보의 worker 구조에 맞춰 다시 실행한다.

원본이 후보에서 실패하는 이유: (1) 고정물이 `__new__`로 worker를 만들어 `al_init`의 속성이 없다. (2) CONFIRMED 앞에 새 스캔 재검증
(`al_verified`)이 추가돼 소스 문자열 단언이 맞지 않는다. 원본의 실패 기록은 runs/full1/cand에 그대로 둔다.
여기서는 al_init을 실제로 호출해 고정물을 만들고, 원본의 동작 시험을 그대로 상속해 실행하며, 바뀐 확정 조건은 양성·음성으로 따로 확인한다."""
import importlib.util
import os
import sys
import time
import types
import unittest
from pathlib import Path

TESTS = Path(os.environ.get('CAPSTONE45_SNAPSHOT', '')) / 'fleet_control' / 'tests'
if not TESTS.is_dir():
    TESTS = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('orig_initial_pose', TESTS / 'test_localization_initial_pose.py')
orig = importlib.util.module_from_spec(spec)
spec.loader.exec_module(orig)
lw = orig.lw
_base_worker = orig.worker


class FakeRobot:
    def __init__(self, base): self.get_clock = base.get_clock
    def create_subscription(self, *a, **k): return None
    def create_publisher(self, *a, **k): return types.SimpleNamespace(publish=lambda m: None)


def worker():
    w = _base_worker()
    w.robot = FakeRobot(w.robot)
    w.al_init(w.robot)
    return w


orig.worker = worker


class InitialPose(orig.InitialPose):
    def test_resend_keeps_first_stamp(self):
        w = worker(); w.init_pub.subs = 1
        sent = []
        w.init_pub.publish = lambda m: sent.append((m.header.stamp.sec, m.header.stamp.nanosec))
        w.robot.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: stamp()))
        n = [100]

        def stamp():
            s = lw.PoseWithCovarianceStamped().header.stamp; n[0] += 1; s.sec = n[0]; return s
        w.send_initial_pose(orig.POSE); w.send_initial_pose(orig.POSE)
        self.assertEqual(set(sent), {(101, 0)})


def converging(planner_ok, verified):
    w = orig.ConfirmNeedsAllowUnknownFalse('test_already_false_confirms_without_call').w(planner_ok)
    w.gate = (time.monotonic(), {'ok': True})
    w.verify = dict(seq=w.applied_seq, x=w.amcl[1], y=w.amcl[2], need_eye=False, t=time.monotonic()) if verified else None
    w.al_verify = lambda *a: None                       # 이 시험은 확정 조건만 본다. 재검증 계산은 test_verify·종단 시험
    return w


class ConfirmNeedsAllowUnknownFalse(unittest.TestCase):
    def test_not_confirmed_until_planner_confirms(self):
        ok = [False]; w = converging(ok, True)
        w.evaluate(); self.assertEqual(w.status, 'CONVERGING'); self.assertIn('allow_unknown', w.detail); self.assertEqual(w.calls, 1)
        w.evaluate(); self.assertEqual(w.calls, 1)
        ok[0] = True; w.last_allow_unknown_try = 0; w.gate = (time.monotonic(), {'ok': True})
        w.evaluate(); self.assertEqual(w.status, 'CONFIRMED'); self.assertIs(w.allow_unknown, False)

    def test_already_false_confirms_without_call(self):
        w = converging([True], True); w.allow_unknown = False
        w.evaluate(); self.assertEqual(w.status, 'CONFIRMED'); self.assertEqual(w.calls, 0)

    def test_planner_ok_alone_no_longer_confirms(self):
        w = converging([True], False); w.allow_unknown = False
        w.evaluate(); self.assertEqual(w.status, 'CONVERGING')

    def test_eye_check_pending_does_not_confirm(self):
        w = converging([True], True); w.allow_unknown = False; w.verify['need_eye'] = True
        w.evaluate(); self.assertEqual(w.status, 'CONVERGING')

    def test_stale_gate_does_not_confirm(self):
        w = converging([True], True); w.allow_unknown = False; w.gate = (time.monotonic() - 10, {'ok': True})
        w.evaluate(); self.assertEqual(w.status, 'CONVERGING')

    def test_verification_of_other_pose_does_not_confirm(self):
        w = converging([True], True); w.allow_unknown = False; w.verify['x'] += 0.5
        w.evaluate(); self.assertEqual(w.status, 'CONVERGING')

    def test_load_no_longer_raises_on_planner(self):
        src = Path(lw.__file__).read_text()
        self.assertNotIn("raise RuntimeError('planner GridBased.allow_unknown could not be set to false')", src)
        i = src.index('self.allow_unknown is False:\n'); j = src.index('if not self.al_verified()', i)
        self.assertLess(j, src.index("self.status, self.detail, self.lost_since = 'CONFIRMED'", i))


if __name__ == '__main__':
    suite = unittest.TestSuite()
    for c in (InitialPose, ConfirmNeedsAllowUnknownFalse):
        suite.addTests(unittest.defaultTestLoader.loadTestsFromTestCase(c))
    sys.exit(not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful())
