"""[11-30] chrony 기준 시각이 낡거나 증거가 끊기면 시계 관문이 닫히고, 원인이 사라져도 스스로 열리지 않는지(합성 시계, ROS 없음).

사용: python3 -s -B integ/tests/test_ref_stale_block.py [실험 폴더 루트]
학습 메모: 합성 시계의 ref_age_s는 '마지막 기준 시각이 몇 초 전인가'다. 판정 상한 300 s(max_chrony_ref_age_s)는 바꾸지 않고 양쪽에서 확인한다.
"""
import sys
import time
import unittest
from pathlib import Path

# 핵심 시험 실행기(run_core_tests.sh)는 실험 폴더 루트를 첫 인자로 넘긴다. unittest가 시험 이름으로 읽지 않도록 먼저 꺼낸다.
ROOT = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 and Path(sys.argv[1]).is_dir() else Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tests'))
from test_clock_link import ChainBase                                              # noqa: E402


class RefStaleBlocks(ChainBase):
    def test_fresh_enough_reference_is_accepted(self):
        self.write(self.central_ctl, {'ref_age_s': 290.0})
        self.up()

    def test_stale_central_reference_never_opens(self):
        """11-30 실차 10분 시험과 같은 상황: 시작부터 낡음 → 한 번도 정상이 아니고 래치도 없다(계속 차단)."""
        self.write(self.central_ctl, {'ref_age_s': 301.0})
        self.start()
        self.assertFalse(self.spin(3.0, lambda: self.gate.ok))
        self.assertEqual((self.gate.reason, self.gate.latched), ('CENTRAL_REF_TIME_STALE', None))
        self.write(self.central_ctl, {'ref_age_s': 1.0})                   # 갱신이 돌아오면, 정상이었던 적이 없으므로 처음 승인 가능
        self.assertTrue(self.spin(3.0, lambda: self.gate.ok), self.gate.reason)

    def test_reference_going_stale_during_operation_latches(self):
        self.up()
        self.write(self.central_ctl, {'ref_age_s': 301.0})
        self.assertTrue(self.spin(3.0, lambda: self.gate.latched is not None))
        self.assertEqual(self.gate.latched, 'CENTRAL_REF_TIME_STALE')
        self.write(self.central_ctl, {'ref_age_s': 1.0})                   # 원인이 사라져도 풀리지 않는다(자동 복귀 없음)
        self.spin(2.0)
        self.assertEqual((self.gate.ok, self.gate.latched), (False, 'CENTRAL_REF_TIME_STALE'))

    def test_link_loss_latches_and_stays(self):
        self.up()
        self.edge.alive = False                                            # Edge의 보고·프로브 응답이 끊김(네트워크 단절)
        started = time.monotonic()
        self.assertTrue(self.spin(4.0, lambda: self.gate.latched is not None))
        took = time.monotonic() - started
        self.assertIn(self.gate.latched, ('EDGE_HEALTH_EXPIRED', 'CLOCK_PROBE_EXPIRED'))
        self.assertLess(took, 3.0)
        print('\nlink loss -> latch %.2f s (%s)' % (took, self.gate.latched))
        self.edge.alive = True
        self.spin(2.0)
        self.assertFalse(self.gate.ok)


del ChainBase

if __name__ == '__main__':
    unittest.main()
