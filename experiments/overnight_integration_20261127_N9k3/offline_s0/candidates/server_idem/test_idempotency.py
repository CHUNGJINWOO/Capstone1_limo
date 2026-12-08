#!/usr/bin/env python3
"""맵핑 명령 idempotency 시험(ROS·HTTP 없음). 사용: test_idempotency.py <fleet_control 사본>

배포본 결함: 중복 검사에서 저장된 plan(세션의 plan)과 새 요청의 plan(START 이외는 None)을 비교해, START 이외 명령을 같은
요청 키로 재전송하면 duplicate 가 아니라 409 idempotency_conflict 가 됐다. 네트워크 재시도 때 PAUSE·STOP 이 실패처럼 보인다."""
import sys, unittest
from pathlib import Path
FC = Path(sys.argv.pop(1)).resolve(); sys.path[:0] = [str(FC / 'server'), str(FC / 'tests')]
import test_web_mapping_session as W  # noqa: E402
from fleet_server.service import ApiError  # noqa: E402


class Idem(unittest.TestCase):
    setUp = W.MappingSessionTests.setUp
    fresh, req, worker, complete, start = (getattr(W.MappingSessionTests, n) for n in ('fresh', 'req', 'worker', 'complete', 'start'))

    def send(self, action, key, sid, **extra):
        self.fresh()
        return self.f.request_operation('R', 'operator', dict(action=action, epoch=self.epoch, idempotency_key=key, session_id=sid, **extra))

    def count(self):
        return self.f.db.one('SELECT COUNT(*) n FROM operation_requests')['n']

    def conflict(self, fn):
        with self.assertRaises(ApiError) as e:
            fn()
        return e.exception.code

    def test_each_non_start_action_is_idempotent(self):
        sid = self.start()
        for action, evidence in (('PAUSE', dict(frontier_paused=True, goal_terminal=True)),
                                 ('SAVE', dict(yaml_ok=True, pgm_ok=True, posegraph_ok=True)),
                                 ('RESUME', dict(slam_running=True, frontier_running=True)),
                                 ('STOP', dict(frontier_stopped=True, goal_terminal=True))):
            a = self.send(action, 'key-' + action, sid)
            n = self.count()
            b = self.send(action, 'key-' + action, sid)                      # 처리 중 재전송
            self.assertTrue(b['duplicate'], action); self.assertEqual(a['command_id'], b['command_id'])
            self.complete(a, evidence)
            c = self.send(action, 'key-' + action, sid)                      # 완료 뒤 재전송
            self.assertTrue(c['duplicate'], action); self.assertEqual(self.count(), n, action)
            self.assertIsNone(self.worker('poll', session_id=sid).get('command'), action)   # 새 실행 명령 없음

    def test_old_resume_key_after_pause_does_not_resume(self):
        sid = self.start()
        p = self.send('PAUSE', 'p1', sid); self.complete(p, dict(frontier_paused=True, goal_terminal=True))
        r = self.send('RESUME', 'r1', sid); self.complete(r, dict(slam_running=True, frontier_running=True))
        p = self.send('PAUSE', 'p2', sid); self.complete(p, dict(frontier_paused=True, goal_terminal=True))
        self.assertTrue(self.send('RESUME', 'r1', sid)['duplicate'])
        self.assertEqual(self.f.operation_status('R')['state'], 'PAUSED')
        self.assertIsNone(self.worker('poll', session_id=sid).get('command'))

    def test_key_reused_for_other_request_conflicts(self):
        sid = self.start()
        self.send('PAUSE', 'k', sid)
        self.assertEqual(self.conflict(lambda: self.send('STOP', 'k', sid)), 'idempotency_conflict')
        self.assertEqual(self.conflict(lambda: self.send('PAUSE', 'k', '0' * 32)), 'idempotency_conflict')

    def test_start_plan_change_still_conflicts(self):
        self.fresh()
        body = dict(action='START', epoch=self.epoch, idempotency_key='s')
        self.f.request_operation('R', 'operator', body)
        self.assertEqual(self.conflict(lambda: self.f.request_operation('R', 'operator', dict(body, limits={'max_goals': 3}))), 'idempotency_conflict')

    def test_lease_change_blocks_old_key(self):
        sid = self.start(); self.send('PAUSE', 'p', sid)
        self.f.lease_action('R', W.OP, 'release'); self.epoch = self.f.lease_action('R', W.OP, 'acquire', 60)['epoch']
        self.assertIn(self.conflict(lambda: self.send('PAUSE', 'p', sid)), ('idempotency_conflict', 'operation_state_conflict', 'session_conflict'))


unittest.main(verbosity=2)
