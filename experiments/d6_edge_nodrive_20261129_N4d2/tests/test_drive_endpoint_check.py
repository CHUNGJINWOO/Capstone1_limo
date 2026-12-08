"""[D6 2026-11-30] drive_endpoint_check.verdict 단위 시험(판정 함수만). 실행: source ROS 뒤 python3 -s -B tests/test_drive_endpoint_check.py"""
import sys, unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from drive_endpoint_check import verdict
Z = {'/cmd_vel': (0, 0)}


class T(unittest.TestCase):
    def test_clean_needs_control(self):
        self.assertEqual(verdict(1, {}, Z), ('NO_DRIVE_ENDPOINTS', 0))
        self.assertEqual(verdict(0, {}, Z)[1], 2)                                   # 대조를 못 찾으면 0이어도 통과가 아니다

    def test_expected_missing_is_uncertain(self):
        self.assertEqual(verdict(1, {'/d6/nodrive/gate_sink': 0}, Z)[1], 2)
        self.assertEqual(verdict(1, {'/d6/nodrive/gate_sink': 1}, Z)[1], 0)

    def test_found_wins_over_uncertain(self):
        self.assertEqual(verdict(0, {}, {'/cmd_vel': (0, 1)}), ('ENDPOINTS_FOUND', 1))
        self.assertEqual(verdict(1, {}, {'/cmd_vel': (1, 0)}), ('ENDPOINTS_FOUND', 1))


unittest.main(verbosity=1)
