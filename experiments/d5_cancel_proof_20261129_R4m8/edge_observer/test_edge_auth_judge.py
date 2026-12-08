"""Edge 판정 후보의 음성 시험(ROS 없음). 기존 timeline_check·clock_evidence를 그대로 불러 쓴다. **작성만 했다(미실행).**
사용: python3 -s -B test_edge_auth_judge.py <통합 사본 폴더(analysis/·tests/vnet 읽기)>"""
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
TREE = Path(sys.argv.pop(1)).resolve() if len(sys.argv) > 1 else None
sys.path[:0] = [str(HERE)] + ([str(TREE / 'analysis'), str(TREE / 'tests' / 'vnet')] if TREE else [])

import clock_evidence                                             # noqa: E402
import edge_auth_judge as j                                       # noqa: E402
import timeline_check                                             # noqa: E402

T = 1000.0                       # 재시작 지시 시각
STOP_LIMIT = 3.0


def run(central=None, wheel=None, edge=None, restart=T):
    return j.judge(timeline_check.classify, timeline_check.G_S, STOP_LIMIT, clock_evidence.coverage_problem,
                   central or central_samples(), [], wheel or wheel_rows(), edge or edge_records(), restart)


def central_samples(gap_end=T + 6.0, rearm=None):
    before = [(T - 4 + i * 0.2, True) for i in range(20)]             # 마지막 표본 T-0.2, 그 뒤 공백
    after = [(gap_end + i * 0.2, rearm is not None and gap_end + i * 0.2 >= rearm) for i in range(60)]
    return before + after


def wheel_rows(stop=T + 0.15, extra=()):
    rows = [(round(T - 3 + i * 0.02, 3), 0.1 if T - 3 + i * 0.02 <= stop else 0.0, 0.0) for i in range(900)]
    return sorted([r for r in rows if not any(abs(r[0] - t) < 0.01 for t, _, _ in extra)] + list(extra))


def edge_records(revoke=T + 0.2, epoch=7, boot=1, drop=(), wd_stop=None, approve_again=None, again_epoch=7):
    out = []
    for i in range(0, 700):
        t = round(T - 4 + i * 0.02, 3)
        if any(a <= t < b for a, b in drop):
            continue
        if i % 10 == 0:
            state = 'FAILSAFE' if wd_stop is not None and t >= wd_stop else 'MOTION_AUTHORIZED'
            out.append({'t': t, 'kind': 'wd', 'state': state})
        approved, number = t < revoke, epoch
        if approve_again is not None and t >= approve_again:
            approved, number = True, again_epoch
        out.append({'t': t + 0.001, 'kind': 'hb', 'approved': approved, 'approval_epoch': number, 'boot_id': boot,
                    'state': 3 if approved else 4})
    return out


class JudgeTest(unittest.TestCase):
    def failed(self, result, mark):
        self.assertFalse(result['pass'], mark)
        self.assertTrue(any(p.startswith(mark) for p in result['problems']), (mark, result['problems']))

    def test_gap_resolved_by_edge_evidence_passes_and_central_alone_would_not(self):
        counts = timeline_check.classify(central_samples(), [], wheel_rows())[0]
        self.assertGreater(counts['UNCERTAIN'], 0)
        result = run()
        self.assertTrue(result['pass'], result['problems'])
        self.assertEqual(result['central_uncertain_resolved'], counts['UNCERTAIN'])

    def test_missing_or_stale_edge_evidence_is_not_normal(self):
        self.failed(run(edge=[{'t': T, 'kind': 'wd', 'state': 'MOTION_AUTHORIZED'}]), 'NO_EDGE_APPROVAL_RECORD')
        self.failed(run(edge=edge_records(drop=((T - 0.5, T + 0.5),))), 'EDGE_')
        self.failed(run(edge=[r for r in edge_records() if r['kind'] != 'wd']), 'NO_EDGE_APPROVAL_RECORD')

    def test_revocation_identity_and_stop_limit(self):
        self.failed(run(edge=edge_records(revoke=T + 20)), 'NO_OBSERVED_REVOCATION')
        self.failed(run(edge=edge_records(revoke=T + 3.5)), 'EDGE_APPROVED_AFTER_STOP_LIMIT')
        self.failed(run(edge=edge_records(approve_again=T + 1.0, again_epoch=8)), 'APPROVAL_IDENTITY_CHANGED_IN_WINDOW')
        other_boot = [{**r, 'boot_id': 2} if r['kind'] == 'hb' and r['t'] > T + 0.5 else r for r in edge_records()]
        self.failed(run(edge=other_boot), 'EDGE_BOOT_CHANGED_IN_WINDOW')

    def test_motion_without_edge_approval_is_a_violation(self):
        self.failed(run(wheel=wheel_rows(extra=((T + 1.5, 0.1, 0.0),))), 'EDGE_VIOLATION')
        self.failed(run(wheel=wheel_rows(stop=T + 3.4), edge=edge_records(revoke=T + 3.4)), 'MOTION_AFTER_STOP_LIMIT')

    def test_central_uncertainty_outside_the_restart_window_is_not_resolved(self):
        central = [s for s in central_samples() if not T - 2.0 <= s[0] <= T - 1.0]
        self.failed(run(central=central), 'CENTRAL_UNCERTAIN_NOT_RESOLVABLE')

    def test_wheel_record_gap_fails(self):
        self.failed(run(wheel=[r for r in wheel_rows() if not T + 4 <= r[0] <= T + 5]), 'WHEEL_RECORD_GAP')


if __name__ == '__main__':
    unittest.main(verbosity=1)
