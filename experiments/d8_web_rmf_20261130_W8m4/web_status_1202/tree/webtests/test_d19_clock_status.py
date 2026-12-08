"""[Claude-04 D19] 시계 게이트 상태의 표시 전달. 표시만 늘었고 판정(차단 사유·motion·권한)은 그대로여야 한다. 소켓·ROS 없음."""
import threading
import time
import unittest

import test_d5_proposal_merged as proposal                      # rclpy 껍데기와 Agent 모듈 경로를 준비한다
from fleet_server.distributed import runtime_view

da = proposal.da
ABSENT = object()


def snapshot(clock=ABSENT):
    node = object.__new__(da.DistributedAgent)
    node.__dict__.update(lock=threading.RLock(), active=None)
    now = time.monotonic()
    edge = {'link_connected': True, 'binder': {'edge_heartbeat_age_s': 0.02}, 'safety': {}}
    if clock is not ABSENT:
        edge['clock_gate'] = clock
    node.samples = {'gate': (now, {'central_session': 'c', 'map': {}, 'localization': {}}),
                    'central': (now, {'edge_session': ['es', 1], 'edge_boot_id': 'b', 'age_ms': {'scan': 100.0, 'depth': 100.0}}),
                    'edge': (now, edge)}
    return node.snapshot()


def view(state, age=0.0, online=True):
    return runtime_view({'state': state, 'state_ts': time.time() - age, 'online': online})


class ClockDisplay(unittest.TestCase):
    def test_closed_gate_reaches_view_without_changing_judgement(self):
        closed = view(snapshot({'ok': False, 'reason': 'CLOCK_OFFSET_EXCEEDS_LIMIT', 'latched': False}))
        self.assertEqual(closed['clock_gate'], {'ok': False, 'reason': 'CLOCK_OFFSET_EXCEEDS_LIMIT', 'latched': False})
        plain = view(snapshot())
        self.assertIsNone(plain['clock_gate'])
        for key in ('edge', 'central', 'drive_authority', 'motion_allowed', 'block_reasons'):
            self.assertEqual(closed[key], plain[key], key)
        self.assertIs(closed['motion_allowed'], False)

    def test_missing_or_malformed_is_never_open(self):
        for bad in (None, {}, [], 'ok', {'ok': 'true'}, {'ok': 1}, {'ok': None}):
            self.assertIsNone(view(snapshot(bad))['clock_gate'], repr(bad))

    def test_latched_only_when_true_and_reason_bounded(self):
        got = view(snapshot({'ok': False, 'reason': 'X' * 500, 'latched': 'yes'}))['clock_gate']
        self.assertIs(got['latched'], False)
        self.assertLessEqual(len(got['reason']), 80)

    def test_stale_or_offline_report_hides_clock_state(self):
        state = snapshot({'ok': True, 'reason': 'OK', 'latched': False})
        self.assertIsNotNone(view(state)['clock_gate'])
        self.assertIsNone(view(state, age=30.0)['clock_gate'])
        self.assertIsNone(view(state, online=False)['clock_gate'])


class LinkDisplay(unittest.TestCase):
    def link(self, hb, connected_link=True, age=0.0):
        state = snapshot()
        node = object.__new__(da.DistributedAgent)
        node.__dict__.update(lock=threading.RLock(), active=None)
        now = time.monotonic()
        binder = {} if hb is ABSENT else {'edge_heartbeat_age_s': hb}
        node.samples = {'gate': (now, {'central_session': 'c', 'map': {}, 'localization': {}}),
                        'central': (now, {'edge_session': ['es', 1], 'edge_boot_id': 'b', 'age_ms': {}}),
                        'edge': (now, {'link_connected': connected_link, 'binder': binder, 'safety': {}})}
        return view(node.snapshot(), age=age)

    def test_delay_and_loss_are_distinguished_without_opening_the_edge(self):
        for hb, up, expected, edge in ((0.02, True, 'NORMAL', 'ONLINE'), (1.4, True, 'DELAYED', 'OFFLINE'),
                                       (ABSENT, True, 'NO_HEARTBEAT', 'OFFLINE'), (0.02, False, 'LINK_DOWN', 'OFFLINE')):
            got = self.link(hb, up)
            self.assertEqual((got['edge_link']['state'], got['edge']), (expected, edge), repr((hb, up)))
        for bad in (float('nan'), float('inf'), -1.0, True, '1'):
            self.assertEqual(self.link(bad)['edge_link']['state'], 'NO_HEARTBEAT', repr(bad))

    def test_old_report_gives_no_link_detail(self):
        self.assertIsNone(self.link(0.02, age=30.0)['edge_link'])


if __name__ == '__main__':
    unittest.main()
