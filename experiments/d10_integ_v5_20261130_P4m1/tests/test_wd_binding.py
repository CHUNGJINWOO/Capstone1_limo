"""브리지·중계의 서버 결속 단위 시험. ROS 노드·DDS를 만들지 않는다(모의 그래프). ROS 환경(source)만 필요하다.
실행: python3 -s -B tests/test_wd_binding.py   (제품 수정이 적용된 사본에서)
보는 것: 서버 교체 때 상태·취소 증거 무효화, 지나간 증거 거부, 0.5 s 안정화와 유휴 증명의 구분, 정지 경로(전체 취소 전달) 유지."""
import json
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

EXP = Path(__file__).resolve().parent.parent
DIST = EXP.parents[1].parent / 'Capstone1_limo_distributed_20261126/capstone_ws/install/dist'
sys.path[:0] = [str(EXP / 'candidate/edge_link'), str(EXP / 'candidate/gate'),
                str(DIST / 'limo_robot_agent/lib/python3.10/site-packages')]

import edge_watchdog_relay as relay_mod          # noqa: E402
import watchdog_bridge as bridge_mod             # noqa: E402
from limo_robot_agent import motion_watchdog     # noqa: E402

S1, S2 = 'aa' * 24, 'bb' * 24
GOAL = 'cd' * 16


class Pub:
    def __init__(self):
        self.sent, self.destroyed = [], False

    def publish(self, m):
        assert not self.destroyed, 'destroyed publisher used'
        self.sent.append(m)


class Fut:
    def __init__(self, result=None):
        self.value, self.set_called, self.callbacks, self._result = None, False, [], result

    def done(self):
        return self.set_called

    def set_result(self, v):
        self.value, self.set_called = v, True

    def add_done_callback(self, f):
        self.callbacks.append(f)

    def result(self):
        return self._result


# ---------------------------------------------------------------- 중계
def make_relay():
    r = relay_mod.Relay.__new__(relay_mod.Relay)
    r.token, r.token_sent, r.last, r.active_sent, r.pending = 0, {}, None, None, {}
    r.stats = {k: 0 for k in ('accepted', 'stale_token', 'replayed', 'no_agent', 'bad', 'cancel_timeout', 'late_boot', 'reply_unbound')}
    r.token_pub, r.hb_pub, r.speed_pub, r.cancel_pub, r.diag_pub = Pub(), Pub(), Pub(), Pub(), Pub()
    r.last_speed_seq, r.binding, r.retired_boots, r.status_pub, r.bind_lock = None, None, [], None, threading.RLock()
    r.created = []

    def create_publisher(*_):
        r.created.append(Pub())
        return r.created[-1]
    r.create_publisher = create_publisher
    r.destroy_publisher = lambda p: setattr(p, 'destroyed', True)
    return r


class Feed:
    def __init__(self, r):
        self.r, self.seq = r, {}

    def __call__(self, boot='B1', server=S1, observed=1.0, received=False, active=(), reply=None, seq=None):
        self.seq[boot] = self.seq.get(boot, 0) + 1 if seq is None else seq
        self.r.token += 1
        self.r.token_sent[self.r.token] = time.monotonic()
        nav = {'publishers': 1, 'ready': True, 'received': received, 'active': [list(a) for a in active], 'observed_s': observed}
        if server != 'absent':
            nav['server'] = server
        d = {'bridge_boot': boot, 'seq': self.seq[boot], 'echo_token': self.r.token, 'nav': nav, 'goal_uuids': [],
             'agent': {'boot_id': 'A', 'healthy': True, 'tasks_age_s': 0.01, 'age_s': 0.01}, 'cancel_reply': reply}
        self.r.on_supervision(SimpleNamespace(data=json.dumps(d)))


def ask(r):
    """on_cancel이 하는 것과 같은 기록(요청 때의 결속)."""
    rid, fut = 'rid%d' % len(r.pending), Fut()
    r.pending[rid] = (fut, time.monotonic() + 1.5, r.binding if r.status_pub is not None else None)
    return rid, fut


def ok_reply(rid, server):
    return {'id': rid, 'server': server, 'return_code': 0, 'goals_canceling': []}


class RelayBinding(unittest.TestCase):
    def setUp(self):
        self.r = make_relay()
        self.feed = Feed(self.r)

    def test_old_bridge_without_server_never_opens_status(self):
        for _ in range(5):
            self.feed(server='absent', received=True)
        self.assertIsNone(self.r.status_pub)
        self.assertEqual(self.r.created, [])
        self.assertEqual(len(self.r.hb_pub.sent), 5)              # 하트비트 동작은 그대로

    def test_settle_is_required_before_opening(self):
        self.feed(observed=0.2, received=True)
        self.assertIsNone(self.r.status_pub)
        self.feed(observed=0.6, received=True)
        self.assertIsNotNone(self.r.status_pub)

    def test_no_status_is_never_synthesised(self):
        self.feed(received=False)
        self.assertIsNotNone(self.r.status_pub)
        self.assertEqual(self.r.status_pub.sent, [])              # '상태 없음'은 빈 상태 발행이 아니다

    def test_real_empty_status_is_forwarded(self):
        self.feed(received=True, active=())
        self.assertEqual([len(m.status_list) for m in self.r.status_pub.sent], [0])

    def test_server_change_discards_old_goal_without_declaring_it_over(self):
        self.feed(received=True, active=[(GOAL, 2)])
        old = self.r.status_pub
        self.feed(server=S2, observed=0.1)
        self.assertTrue(old.destroyed)
        self.assertIsNone(self.r.status_pub)
        self.feed(server=S2, observed=0.6, received=False)
        self.assertIsNot(self.r.status_pub, old)
        self.assertEqual(self.r.status_pub.sent, [])

    def test_new_bridge_boot_rebinds_and_late_old_boot_is_ignored(self):
        self.feed(received=True, active=[(GOAL, 2)])
        self.feed(boot='B2', server=S2, observed=0.1)
        hb = len(self.r.hb_pub.sent)
        self.feed(boot='B1', server=S1, received=True, active=[(GOAL, 2)], seq=999)
        self.assertEqual(self.r.stats['late_boot'], 1)
        self.assertEqual(len(self.r.hb_pub.sent), hb)
        self.assertEqual(self.r.binding, ('B2', S2))
        self.assertIsNone(self.r.status_pub)

    def test_late_lower_sequence_is_rejected(self):
        self.feed(server=S1, seq=10)
        self.feed(server=S2, observed=0.1, seq=11)
        self.feed(server=S1, received=True, active=[(GOAL, 2)], seq=9)
        self.assertEqual(self.r.stats['replayed'], 1)
        self.assertEqual(self.r.binding, ('B1', S2))

    def test_identity_loss_closes_status_and_needs_new_settle(self):
        self.feed()
        first = self.r.status_pub
        self.feed(server=None, observed=None)
        self.assertTrue(first.destroyed)
        self.feed(observed=0.1)
        self.assertIsNone(self.r.status_pub)
        self.feed(observed=0.6)
        self.assertIsNot(self.r.status_pub, first)


class RelayCancelEvidence(unittest.TestCase):
    def setUp(self):
        self.r = make_relay()
        self.feed = Feed(self.r)

    def test_reply_from_bound_server_is_accepted(self):
        self.feed()
        rid, fut = ask(self.r)
        self.feed(reply=ok_reply(rid, S1))
        self.assertEqual(fut.value['return_code'], 0)

    def test_late_reply_from_previous_server_is_rejected(self):
        self.feed()
        rid, fut = ask(self.r)
        self.feed(server=S2, observed=0.6, reply=ok_reply(rid, S1))
        self.assertTrue(fut.done())
        self.assertIsNone(fut.value)
        self.assertEqual(self.r.stats['reply_unbound'], 1)

    def test_request_made_before_binding_is_not_proof(self):
        rid, fut = ask(self.r)
        self.feed(reply=ok_reply(rid, S1))
        self.assertIsNone(fut.value)

    def test_unbound_reply_is_not_proof(self):
        self.feed()
        rid, fut = ask(self.r)
        self.feed(reply=ok_reply(rid, None))
        self.assertIsNone(fut.value)

    def test_reply_from_retired_boot_is_ignored(self):
        self.feed()
        rid, fut = ask(self.r)
        self.feed(boot='B2', server=S2, observed=0.1)
        self.feed(boot='B1', server=S1, reply=ok_reply(rid, S1), seq=999)
        self.assertFalse(fut.done())          # 응답은 시간 초과로 거부된다


# ---------------------------------------------------------------- 브리지
class Info:
    def __init__(self, gid):
        self.endpoint_gid = list(bytes.fromhex(gid))


class Client:
    def __init__(self):
        self.calls = []

    def service_is_ready(self):
        return True

    def call_async(self, req):
        self.calls.append(Fut(SimpleNamespace(return_code=0, goals_canceling=[])))
        return self.calls[-1]


def make_bridge(gids):
    b = bridge_mod.Bridge.__new__(bridge_mod.Bridge)
    b.boot, b.seq, b.agent, b.gate, b.nav, b.reply, b.seen_req, b.speed = 'B', 0, None, None, None, None, set(), None
    b.server, b.server_since, b.status_sub, b.pub, b.cancel = None, None, object(), Pub(), Client()
    b.gids, b.subs, b.removed = list(gids), [], []
    b.get_publishers_info_by_topic = lambda t: [Info(g) for g in b.gids]
    b.count_publishers = lambda t: len(b.gids)

    def create_subscription(*_):
        b.subs.append(object())
        return b.subs[-1]
    b.create_subscription = create_subscription
    b.destroy_subscription = b.removed.append
    return b


def sent(b):
    return json.loads(b.pub.sent[-1].data)


def cancel(b, rid):
    b.on_cancel_request(SimpleNamespace(data=json.dumps({'id': rid})))
    return b.cancel.calls[-1]


def finish(f):
    for cb in f.callbacks:
        cb(f)


class BridgeBinding(unittest.TestCase):
    def test_reports_server_and_observation_age(self):
        b = make_bridge([S1])
        b.tick()
        b.tick()
        nav = sent(b)['nav']
        self.assertEqual(nav['server'], S1)
        self.assertGreaterEqual(nav['observed_s'], 0.0)
        self.assertEqual(len(b.subs), 1)

    def test_change_drops_status_and_reply_and_resubscribes(self):
        b = make_bridge([S1])
        b.tick()
        b.nav, b.reply = [[GOAL, 2]], (time.monotonic(), {'id': 'x', 'server': S1})
        b.gids = [S2]
        b.tick()
        d = sent(b)
        self.assertFalse(d['nav']['received'])
        self.assertIsNone(d['cancel_reply'])
        self.assertEqual(d['nav']['server'], S2)
        self.assertEqual(len(b.subs), 2)

    def test_unidentified_server_is_unknown(self):
        for gids in ([], [S1, S2], ['00' * 24]):
            b = make_bridge(gids)
            b.tick()
            nav = sent(b)['nav']
            self.assertIsNone(nav['server'], gids)
            self.assertIsNone(nav['observed_s'], gids)

    def test_graph_query_failure_is_unknown(self):
        b = make_bridge([S1])
        b.tick()

        def boom(_):
            raise RuntimeError('graph')
        b.get_publishers_info_by_topic = boom
        b.tick()
        self.assertIsNone(sent(b)['nav']['server'])

    def test_cancel_reply_bound_when_server_stable(self):
        b = make_bridge([S1])
        b.tick()
        finish(cancel(b, 'a'))
        self.assertEqual(b.reply[1]['server'], S1)

    def test_cancel_reply_unbound_when_server_changed_during_call(self):
        b = make_bridge([S1])
        b.tick()
        f = cancel(b, 'a')
        b.gids = [S2]
        finish(f)                                            # 아직 observe 전이어도 결속하지 않는다
        self.assertIsNone(b.reply[1]['server'])

    def test_cancel_is_always_forwarded(self):
        b = make_bridge([S1, S2])                            # 서버 2개: 신원은 모르지만 정지 방향 요청은 보낸다
        b.tick()
        f = cancel(b, 'a')
        self.assertEqual(len(b.cancel.calls), 1)
        finish(f)
        self.assertIsNone(b.reply[1]['server'])


# ---------------------------------------------------------------- 기존 Watchdog 유휴 증명(수정 없음)이 안정화만으로 풀리지 않음
def view(**over):
    base = dict(idle_proof_t=None, proof_max_age=1.5, status_identity_ok=True, status_gid='g', status_pubs=1,
                status_pub_since=100.0, status_settle=0.5, nav_active=None, nav_status_t=None)
    return SimpleNamespace(**{**base, **over})


class WatchdogProofStillRequired(unittest.TestCase):
    def proven(self, now=101.0, **over):
        return motion_watchdog.MotionWatchdog.idle_proven(view(**over), now)

    def test_settled_publisher_without_cancel_answer_is_not_idle(self):
        self.assertFalse(self.proven())

    def test_cancel_answer_from_before_settle_is_not_idle(self):
        self.assertFalse(self.proven(idle_proof_t=100.3))

    def test_cancel_answer_after_settle_with_no_status_is_idle(self):
        self.assertTrue(self.proven(idle_proof_t=100.6))

    def test_active_goal_blocks(self):
        self.assertFalse(self.proven(idle_proof_t=100.6, nav_active=1, nav_status_t=100.2))

    def test_no_publisher_blocks(self):
        self.assertFalse(self.proven(idle_proof_t=100.6, status_pubs=0, status_pub_since=None))


if __name__ == '__main__':
    unittest.main(verbosity=1)
