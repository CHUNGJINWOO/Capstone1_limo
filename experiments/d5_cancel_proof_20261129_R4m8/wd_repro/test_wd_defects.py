"""Watchdog 결속 결함 6종의 **동작** 재현 시험. 같은 시험을 수정 전(M6c4)과 수정 후 코드에 돌린다. **작성만 했다(미실행).**

사용(ROS 환경 source 필요, 노드·DDS는 만들지 않음): test_wd_defects.py <candidate/ 가 있는 트리> <old|new>
판정: old에서는 D1–D6이 **FAIL**(ERROR 아님)·C1–C2 PASS, new에서는 모두 PASS일 때만 종료 0.
외부에서 보이는 것(브리지의 supervision JSON, 중계의 발행·취소 응답)만 판정한다. 두 판의 내부 차이는 아래 연결부가 흡수한다:
옛 브리지는 상태의 writer를 받을 수 없으므로(그것이 결함이다) '그 writer의 메시지가 도착했다'를 구독 콜백 호출로 흉내 낸다.
대역 수준이며 실제 DDS에서의 도착 순서는 확인하지 않는다.
"""
import json
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

TREE, VERSION = Path(sys.argv[1]).resolve(), sys.argv[2]
sys.path[:0] = [str(TREE / 'candidate/edge_link'), str(TREE / 'candidate/gate')]

import edge_watchdog_relay as relay_mod          # noqa: E402
import watchdog_bridge as bridge_mod             # noqa: E402

NEW = hasattr(bridge_mod.Bridge, 'update_status')
S1, S2 = 'aa' * 24, 'bb' * 24
GOAL = 'cd' * 16


class Pub:
    def __init__(self):
        self.sent, self.destroyed = [], False

    def publish(self, m):
        assert not self.destroyed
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


class Client:
    def __init__(self):
        self.calls, self.destroyed = [], False

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.calls.append(Fut(SimpleNamespace(return_code=0, goals_canceling=[])))
        return self.calls[-1]


class Source:
    fault = None

    def __init__(self):
        self.pending = []

    def drain(self):
        out, self.pending = self.pending, []
        return out

    def healthy(self, now):
        return True


def bridge(gids):
    b = bridge_mod.Bridge.__new__(bridge_mod.Bridge)
    b.boot, b.seq, b.agent, b.gate, b.nav, b.reply, b.seen_req, b.speed = 'B1', 0, None, None, None, None, set(), None
    b.server, b.server_since, b.status_sub, b.pub, b.cancel, b.proof_cancel = None, None, object(), Pub(), Client(), Client()
    b.generation, b.late_replies, b.writers, b.source = 0, 0, {}, Source()
    b.gids, b.clients = list(gids), [b.cancel, b.proof_cancel]
    b.get_publishers_info_by_topic = lambda topic: [SimpleNamespace(endpoint_gid=list(bytes.fromhex(g))) for g in b.gids]
    b.count_publishers = lambda topic: len(b.gids)
    b.create_subscription = lambda *a: object()
    b.destroy_subscription = lambda s: None

    def create_client(*a):
        b.clients.append(Client())
        return b.clients[-1]
    b.create_client = create_client
    b.destroy_client = lambda c: setattr(c, 'destroyed', True)
    return b


def deliver(b, writer, goals):
    """'writer가 보낸 상태가 도착했다'."""
    if NEW:
        b.source.pending.append({'kind': 'status', 'writer': writer, 'active': [[g, 2] for g in goals]})
        return
    items = [SimpleNamespace(status=2, goal_info=SimpleNamespace(goal_id=SimpleNamespace(uuid=list(bytes.fromhex(g))))) for g in goals]
    b.on_status(SimpleNamespace(status_list=items))


def view(b):
    b.tick()
    return json.loads(b.pub.sent[-1].data)


def cancel(b, rid):
    before = {id(c): len(c.calls) for c in b.clients}
    b.on_cancel_request(SimpleNamespace(data=json.dumps({'id': rid})))
    return next((c.calls[-1] for c in b.clients if len(c.calls) > before.get(id(c), 0)), None)


def finish(f):
    for callback in f.callbacks:
        callback(f)


def relay():
    r = relay_mod.Relay.__new__(relay_mod.Relay)
    r.token, r.token_sent, r.last, r.active_sent, r.pending = 0, {}, None, None, {}
    r.stats = {k: 0 for k in ('accepted', 'stale_token', 'replayed', 'no_agent', 'bad', 'cancel_timeout', 'late_boot', 'reply_unbound',
                              'reply_unverified')}
    r.token_pub, r.hb_pub, r.speed_pub, r.cancel_pub, r.diag_pub = Pub(), Pub(), Pub(), Pub(), Pub()
    r.last_speed_seq, r.binding, r.retired_boots, r.status_pub, r.bind_lock = None, None, [], None, threading.RLock()
    r.create_publisher = lambda *a: Pub()
    r.destroy_publisher = lambda p: setattr(p, 'destroyed', True)
    r.seq = {}
    return r


def feed(r, boot='B1', server=S1, observed=1.0, received=False, active=(), reply=None, channel=True, seq=None):
    r.seq[boot] = r.seq.get(boot, 0) + 1 if seq is None else seq
    r.token += 1
    r.token_sent[r.token] = time.monotonic()
    nav = {'publishers': 1, 'ready': True, 'received': received, 'active': [list(a) for a in active], 'observed_s': observed,
           'server': server}
    if channel is not None:
        nav['writer_channel_ok'] = channel                 # 옛 중계는 읽지 않는다
    r.on_supervision(SimpleNamespace(data=json.dumps({
        'bridge_boot': boot, 'seq': r.seq[boot], 'echo_token': r.token, 'nav': nav, 'goal_uuids': [], 'cancel_reply': reply,
        'agent': {'boot_id': 'A', 'healthy': True, 'tasks_age_s': 0.01, 'age_s': 0.01}})))


def ask(r):
    rid, future = 'rid%d' % len(r.pending), Fut()
    r.pending[rid] = (future, time.monotonic() + 1.5, r.binding if r.status_pub is not None else None)
    return rid, future


class Defects(unittest.TestCase):
    def test_D1_late_status_of_replaced_server_is_not_current(self):
        b = bridge([S1])
        view(b)
        b.gids = [S2]
        view(b)
        deliver(b, S1, [GOAL])
        nav = view(b)['nav']
        self.assertEqual(nav['server'], S2)
        self.assertNotIn([GOAL, 2], nav['active'])

    def test_D2_status_of_another_writer_does_not_replace_current(self):
        b = bridge([S1])
        view(b)
        deliver(b, S1, [GOAL])
        view(b)
        deliver(b, S2, [])
        self.assertEqual(view(b)['nav']['active'], [[GOAL, 2]])

    def test_D3_late_cancel_reply_after_server_change_is_not_forwarded(self):
        b = bridge([S1])
        view(b)
        future = cancel(b, 'a')
        b.gids = [S2]
        view(b)
        finish(future)
        self.assertIsNone(view(b)['cancel_reply'])

    def test_D4_reply_of_old_server_before_graph_update_is_not_proof(self):
        b = bridge([S1])
        view(b)
        r = relay()
        feed(r)
        rid, answer = ask(r)
        finish(cancel(b, rid))                              # 그래프는 아직 옛 서버를 보여 준다
        feed(r, reply=b.reply[1])
        self.assertTrue(answer.done())
        self.assertIsNone(answer.value)

    def test_D5_reply_without_responder_identity_is_not_proof(self):
        r = relay()
        feed(r)
        rid, answer = ask(r)
        feed(r, reply={'id': rid, 'server': S1, 'return_code': 0, 'goals_canceling': []})
        self.assertTrue(answer.done())
        self.assertIsNone(answer.value)

    def test_D6_without_a_verified_writer_channel_no_status_publisher(self):
        r = relay()
        for _ in range(3):
            feed(r, received=True, active=[(GOAL, 2)], channel=None)
        self.assertIsNone(r.status_pub)
        self.assertTrue(all(json.loads(m.data)['healthy'] is False for m in r.hb_pub.sent))


class Controls(unittest.TestCase):
    def test_C1_stop_request_is_sent_even_when_server_identity_is_unknown(self):
        b = bridge([S1, S2])
        view(b)
        self.assertIsNotNone(cancel(b, 'a'))

    def test_C2_evidence_of_a_retired_bridge_boot_is_ignored(self):
        r = relay()
        feed(r)
        feed(r, boot='B2', server=S2, observed=0.1)
        count = len(r.hb_pub.sent)
        feed(r, boot='B1', server=S1, seq=999)
        self.assertEqual((r.stats['late_boot'], len(r.hb_pub.sent)), (1, count))


def main():
    suite = unittest.TestSuite([unittest.defaultTestLoader.loadTestsFromTestCase(c) for c in (Defects, Controls)])
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    failed = {t.id().rsplit('.', 1)[1].split('_')[1] for t, _ in result.failures}
    errors = [t.id() for t, _ in result.errors]
    want = {'D1', 'D2', 'D3', 'D4', 'D5', 'D6'} if VERSION == 'old' else set()
    ok = VERSION in ('old', 'new') and NEW == (VERSION == 'new') and result.testsRun == 8 and not errors and failed == want
    print('WD_REPRO version=%s code_is_new=%s failed=%s errors=%d result=%s' % (VERSION, NEW, sorted(failed), len(errors),
                                                                           'AS_EXPECTED' if ok else 'NOT_AS_EXPECTED'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
