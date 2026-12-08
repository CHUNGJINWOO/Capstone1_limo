"""[V3e] edge_timeline_check(보고 전용) 시험: 합성 Edge 하트비트·Watchdog·바퀴 기록. 기록 없음은 NO_RECORDS, 승인 밖 출력은 VIOLATION.
실행: python3 -s -B tests/test_edge_timeline_check.py"""
import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'analysis'))
import edge_timeline_check as C                                   # noqa: E402


def run(approved_until, wheel_until, drop_wd=False):
    d = Path(tempfile.mkdtemp(prefix='edgetl-'))
    hb = [{'t': 100 + i * 0.05, 'kind': 'hb', 'approved': 100 + i * 0.05 < approved_until, 'state': 3, 'boot_id': 7, 'approval_epoch': 1}
          for i in range(100)]
    wd = [] if drop_wd else [{'t': 100 + i * 0.1, 'kind': 'wd', 'state': 'MOTION_AUTHORIZED'} for i in range(50)]
    (d / 'edge_auth.jsonl').write_text('\n'.join(json.dumps(x) for x in hb) + '\n')
    (d / 'wd.jsonl').write_text('\n'.join(json.dumps(x) for x in wd) + '\n')
    (d / 'edge_out.csv').write_text('\n'.join('%.3f,%s,0' % (100.5 + i * 0.02, 0.05 if 100.5 + i * 0.02 < wheel_until else 0)
                                              for i in range(150)) + '\n')
    return C.check(d)


class EdgeTimeline(unittest.TestCase):
    def test_output_inside_edge_approval_is_clear(self):
        self.assertEqual(run(103.5, 103.0)[0], 'CLEAR')

    def test_output_after_edge_revocation_is_violation(self):
        self.assertEqual(run(102.0, 104.0)[0], 'VIOLATION')

    def test_missing_watchdog_evidence_is_not_clear(self):
        self.assertEqual(run(103.5, 103.0, drop_wd=True)[0], 'NO_RECORDS')

    def test_missing_files_is_no_records(self):
        self.assertEqual(C.check(Path(tempfile.mkdtemp()))[0], 'NO_RECORDS')


if __name__ == '__main__':
    unittest.main(verbosity=2)
