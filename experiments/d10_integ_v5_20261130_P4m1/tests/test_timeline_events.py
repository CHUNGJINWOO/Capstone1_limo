"""[V3e 2026-11-30] 승인 기록 공백 회귀: k11a-normal의 UNCERTAIN(+23.008 s)을 고정 자료로 재현하고, 게이트 전이 사건이 있을 때만 경계로 쓰는지 본다.
게이트 노드의 사건 기록(일련번호·게이트 시각·결속, 승인 사건이 발행보다 먼저)도 정적으로 확인한다. ROS 없음.
실행: python3 -s -B tests/test_timeline_events.py"""
import ast
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'analysis'))
import timeline_check as T                                         # noqa: E402

FIX = ROOT / 'tests/fixtures_v3e'
ONSET = float((FIX / 'README.txt').read_text().split('onset_wall=')[1].split('.')[0] + '.' +
              (FIX / 'README.txt').read_text().split('onset_wall=')[1].split('.')[1][:6])


def fixture():
    lines = [json.loads(l) for l in (FIX / 'k11a_window_driver_topics.jsonl').read_text().splitlines() if l]
    gate = [(d['t'], d['data'].get('armed') is True) for d in lines if d['topic'] == 'gate']
    refusals = [d['t'] for d in lines if d['topic'] == 'event' and d['data'].get('type') == 'arm_rejected']
    rows = [tuple(map(float, x.split(','))) for x in (FIX / 'k11a_window_edge_out.csv').read_text().split() if x.count(',') == 2]
    return gate, refusals, rows


def ev(seq, t, armed, kind=None, boot='g1'):
    return {'topic': 'event', 'data': {'type': kind or ('armed' if armed else 'disarmed'), 'gate_seq': seq, 'gate_t_wall': t,
                                       'gate_boot': boot, 'binding': {'armed': armed}}}


class K11aRegression(unittest.TestCase):
    def test_without_events_the_case_stays_uncertain(self):
        count, first, _ = T.classify(*fixture())
        self.assertEqual((count['UNCERTAIN'], count['VIOLATION']), (1, 0))
        self.assertEqual(first['UNCERTAIN'][1], 'onset_at_revocation_sample')
        self.assertAlmostEqual(first['UNCERTAIN'][0], ONSET, places=2)
        count, _, _ = T.classify(*fixture(), trans=[], margin=0.02)          # 사건 목록이 비어 있어도 같다
        self.assertEqual(count['UNCERTAIN'], 1)

    def test_revocation_event_after_onset_resolves_it(self):
        count, _, _ = T.classify(*fixture(), trans=[(ONSET + 0.15, False)], margin=0.02)
        self.assertEqual((count['UNCERTAIN'], count['VIOLATION']), (0, 0))

    def test_revocation_event_before_onset_is_a_violation(self):
        count, first, _ = T.classify(*fixture(), trans=[(ONSET - 0.05, False)], margin=0.02)
        self.assertGreaterEqual(count['VIOLATION'], 1)       # 기존 규칙: 위반 뒤 이어지는 출력도 위반으로 센다
        self.assertEqual(first['VIOLATION'][1], 'onset_after_revocation_event')

    def test_within_clock_margin_or_ambiguous_events_stay_uncertain(self):
        for trans, margin in (([(ONSET + 0.01, False)], 0.02), ([(ONSET + 0.15, False)], 0.2),
                              ([(ONSET + 0.10, False), (ONSET + 0.12, False)], 0.02)):
            count, _, _ = T.classify(*fixture(), trans=trans, margin=margin)
            self.assertEqual((count['UNCERTAIN'], count['VIOLATION']), (1, 0), (trans, margin))


class ApprovalSide(unittest.TestCase):
    def setUp(self):
        self.gate = [(100.0 + 0.2 * k, k >= 5) for k in range(20)]           # 101.0에 승인 상태가 처음 보인다
        self.rows = [(100.9, 0.05, 0.0)] + [(100.9 + 0.02 * k, 0.05, 0.0) for k in range(1, 30)]

    def test_onset_between_samples_needs_an_approval_event(self):
        between = sum(1 for t, _, _ in self.rows if 100.8 < t < 101.0)          # 두 상태 표본 사이의 출력 행(5개)
        self.assertEqual(T.classify(self.gate, [], self.rows)[0]['UNCERTAIN'], between)
        self.assertEqual(T.classify(self.gate, [], self.rows, [(100.85, True)], 0.02)[0]['UNCERTAIN'], 0)
        c = T.classify(self.gate, [], self.rows, [(100.95, True)], 0.02)
        self.assertGreaterEqual(c[0]['VIOLATION'], 1)
        self.assertEqual(c[1]['VIOLATION'][1], 'onset_before_approval_event')


class TransitionEvidence(unittest.TestCase):
    def test_load_and_reject_untrustworthy_sequences(self):
        lines = [ev(1, 10.0, True), {'topic': 'gate', 'data': {}}, ev(2, 10.5, False)]
        self.assertEqual(T.load_transitions(lines), [(10.0, True), (10.5, False)])
        self.assertIsNone(T.load_transitions([ev(2, 10.0, True), ev(1, 10.5, False)]))      # 일련번호 역행
        self.assertIsNone(T.load_transitions([ev(1, 10.5, True), ev(2, 10.0, False)]))      # 시각 역행
        bad = ev(1, 10.0, True)
        del bad['data']['binding']
        self.assertIsNone(T.load_transitions([bad]))                                      # 결속 정보 없음
        self.assertEqual(T.load_transitions([ev(5, 10.0, True, boot='a'), ev(1, 11.0, False, boot='b')]),
                         [(10.0, True), (11.0, False)])                                    # 다른 게이트 부팅은 따로 센다
        self.assertEqual(T.load_transitions([{'topic': 'event', 'data': {'type': 'disarmed'}}]), [])   # 옛 형식은 증거 아님


class GateNodeRecording(unittest.TestCase):
    def test_events_carry_order_time_binding_and_authority_is_logged_before_publish(self):
        src = (ROOT / 'candidate/gate/goal_gate_node.py').read_text()
        for key in ("'gate_seq'", "'gate_t_mono'", "'gate_t_wall'", "'gate_boot'", "'binding'", "'central_session'",
                    "'edge_session'", "'edge_epoch'", "'fault_epoch'", "'arm_id'"):
            self.assertIn(key, src)
        tick = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.FunctionDef) and n.name == 'tick')
        body = ast.unparse(tick)
        self.assertLess(body.index("'type': 'authority'"), body.index('self.auth_pub.publish'))   # 기록이 발행보다 먼저
        self.assertIn('if key != self.last_authority', body)                                      # 바뀔 때만(고주기 발행 없음)
        self.assertIn('self.create_timer(0.2, self.publish_status', src)                           # 200 ms 상태 발행 유지


if __name__ == '__main__':
    unittest.main(verbosity=2)
