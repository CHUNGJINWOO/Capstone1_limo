"""[Claude-06 12-04 integ2] 지도 내용 대조 · UART 상태 · 서버 재시작 · 제어권 변경. 합성 자료·루프백, ROS 그래프 없음.
거부 시험마다 같은 구성에서 허용되는 양성 대조를 둔다."""
import array, filecmp, json, os, sys, time, unittest
from pathlib import Path
from types import SimpleNamespace as NS

H = Path(os.environ['CAPSTONE_INTEG2'])
import test_recovery_check as rc                                  # noqa: E402
import test_agent_guard as ag                                     # noqa: E402
sys.path.insert(0, str(H / 'bundle/localization/ekf_gate'))
import validity as V                                              # noqa: E402
import map_digest                                                 # noqa: E402
from limo_robot_agent.uart_state import UartWatch                 # noqa: E402

OK_AGES = {'wheel': 0.02, 'imu': 0.01}
S = 1_000_000_000


def recovering(require_map=True, ident='A'):
    v = V.Validity(require_map=require_map)
    t = 0.0
    def run(sec, ages=OK_AGES):
        nonlocal t
        for _ in range(int(sec * 10)):
            t += 0.1; v.step(t, ages, None, True, int(t * S))
        return t
    run(3.0); run(0.2, {'wheel': None, 'imu': None}); v.map(ident); run(5.0)
    return v, run


class GateMap(unittest.TestCase):
    def full(self, v, run, confirm_map, operator_map):
        t = run(0.1); stamp = int(t * S)
        if not v.initial_pose(t, stamp, stamp):
            return 'pose_refused'
        if not v.confirm(t, v.epoch, stamp, 'CONFIRMED', confirm_map):
            return 'confirm_refused'
        if not v.operator(t, v.epoch, stamp, operator_map):
            return 'operator_refused'
        run(0.1)
        return v.state

    def test_positive_control(self):
        self.assertEqual(self.full(*recovering(), 'A', 'A'), V.VALID)

    def test_wrong_or_missing_map_refused(self):
        self.assertEqual(self.full(*recovering(ident=None), 'A', 'A'), 'pose_refused')
        for bad in ('B', None):
            self.assertEqual(self.full(*recovering(), bad, 'A'), 'confirm_refused')
            v, run = recovering()
            self.assertEqual(self.full(v, run, 'A', bad), 'operator_refused')
            self.assertEqual(v.state, V.INVALID)

    def test_map_change_drops_evidence_and_session(self):
        v, run = recovering(); t = run(0.1); stamp = int(t * S)
        v.initial_pose(t, stamp, stamp); v.confirm(t, v.epoch, stamp, 'CONFIRMED', 'A'); epoch = v.epoch
        v.map('B')
        self.assertEqual((v.epoch, v.pose_stamp, v.confirm_at), (epoch + 1, None, None))
        v.map('A')                                                   # 되돌려도 옛 증거는 살아나지 않는다
        self.assertFalse(v.operator(t, epoch, stamp, 'A'))
        self.assertFalse(v.operator(t, v.epoch, stamp, 'A'))

    def test_without_requirement_unchanged(self):
        self.assertEqual(self.full(*recovering(require_map=False, ident=None), None, None), V.VALID)

    def test_map_change_while_valid_does_not_latch(self):               # 정책 기록: VALID 중 지도 교체는 관문이 래치하지 않는다
        v, run = recovering()
        self.assertEqual(self.full(v, run, 'A', 'A'), V.VALID)
        v.map('B'); run(1.0)
        self.assertEqual(v.state, V.VALID)


class Digest(unittest.TestCase):
    def msg(self, data=(0, 100, -1, 0), ox=1.0, kind=array.array):
        d = array.array('b', data) if kind is array.array else list(data)
        return NS(info=NS(width=2, height=2, resolution=0.05, origin=NS(position=NS(x=ox, y=0.0), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))), data=d)

    def test_same_file_and_sensitive(self):
        self.assertTrue(filecmp.cmp(H / 'bundle/localization/ekf_gate/map_digest.py',
                                    H / 'app/fleet_control/agent/limo_robot_agent/limo_robot_agent/map_digest.py', shallow=False))
        a = map_digest.digest(self.msg())
        self.assertEqual(a, map_digest.digest(self.msg(kind=list)))
        self.assertNotEqual(a, map_digest.digest(self.msg(data=(0, 100, 0, 0))))
        self.assertNotEqual(a, map_digest.digest(self.msg(ox=1.05)))


class Uart(unittest.TestCase):
    def test_watch(self):
        w = UartWatch()
        self.assertEqual((w.view(0.0)['seen'], w.view(0.0)['ok']), (False, None))
        w.feed(1.0, 'OK'); self.assertEqual((w.view(1.1)['ok'], w.epoch), (True, 0))
        w.feed(1.2, 'MCU_NOT_READY'); self.assertEqual((w.view(1.3)['ok'], w.epoch), (False, 1))
        w.feed(1.4, 'OK'); self.assertEqual((w.view(1.5)['ok'], w.epoch), (True, 1))
        self.assertEqual((w.view(4.0)['ok'], w.epoch), (False, 2))           # 끊김
        w.feed(4.1, 'OK'); w.feed(9.0, 'OK'); self.assertEqual(w.epoch, 3)   # 아무도 보지 않은 끊김도 센다
        w.feed(9.1, 'INHIBITED x'); self.assertEqual(w.view(9.2)['ok'], False)


class AgentSide(unittest.TestCase):
    def test_click_discarded_when_map_or_driver_wrong(self):
        a = ag.agent(); a.al_operator_check(ag.click()); self.assertEqual(len(a.check_pub.sent), 1)      # 양성 대조
        for change in (lambda a: setattr(a, 'map_now', 'digB'), lambda a: setattr(a, 'map_loaded', None),
                       lambda a: a.gate[1].update(localization_map_digest='digB'),
                       lambda a: setattr(a.robot, 'uart_watch', NS(view=lambda t: {'seen': True, 'ok': False, 'state': 'MCU_NOT_READY'}))):
            a = ag.agent(); change(a); a.al_operator_check(ag.click())
            self.assertEqual(a.check_pub.sent, [])
            self.assertIn('discarded', a.verify_note)

    def test_confirm_not_sent_as_confirmed_on_map_mismatch(self):
        a = ag.agent(); a.pose_source = 'manual'; a.al_publish({}); self.assertEqual(a.confirm_pub.sent[-1]['status'], 'CONFIRMED')
        a = ag.agent(); a.pose_source = 'manual'; a.map_now = 'digB'; a.al_publish({}); self.assertEqual(a.confirm_pub.sent[-1]['status'], 'MAP_MISMATCH')


class WorkerBehaviour(unittest.TestCase):
    """Claude-03 loc_v2 작업자 시험(test_worker_v2)의 네 동작을 병합 작업자의 메서드 이름으로 다시 확인한다."""
    def worker(self, status='CONFIRMED'):
        from limo_robot_agent.localization_worker import LocalizationWorker
        base = ag.agent(status)
        w = LocalizationWorker.__new__(LocalizationWorker)
        w.__dict__.update(base.__dict__)
        w.loc_epoch = w.loc_epoch_seen = 2
        w.robot = base.robot
        return w

    def say(self, w, **d):
        w.on_loc_status(NS(data=json.dumps(d))); w.drop_if_input_lost()

    def test_gate_restart_drops_confirmation(self):
        w = self.worker()
        self.say(w, ok=True, localization='VALID', localization_epoch=2, localization_boot='gb1'); self.assertEqual(w.status, 'CONFIRMED')
        self.say(w, ok=True, localization='INVALID', localization_epoch=2, localization_boot='gb2'); self.assertEqual(w.status, 'WAIT_INITIAL_POSE')

    def test_epoch_change_drops_confirmation(self):
        w = self.worker(); self.say(w, ok=True, localization='INVALID', localization_epoch=3, localization_boot='gb1')
        self.assertEqual(w.status, 'WAIT_INITIAL_POSE')

    def test_invalid_gate_never_shows_confirmed(self):
        w = self.worker()
        self.assertEqual(w.shown_status(), 'UNCONFIRMED_AFTER_INPUT_LOSS')
        _, loc = w.contexts()
        self.assertTrue(loc['localization_status'] != 'CONFIRMED' and loc['localization_map_version_id'] is None)

    def test_confirm_report_names_gate_epoch_pose_and_map(self):
        w = self.worker(); w.pose_source = 'manual'; w.al_publish({})
        self.assertEqual(w.confirm_pub.sent, [{'epoch': 2, 'gate_boot': 'gb1', 'pose_stamp_ns': 1000, 'pose_seq': 3, 'map_version_id': 'mapA',
                                               'map_digest': 'digA', 'source': 'manual', 'status': 'CONFIRMED'}])


class Server(unittest.TestCase):
    setUp, tearDown, report, view, body, call, refused, navigate = (rc.Recovery.setUp, rc.Recovery.tearDown, rc.Recovery.report, rc.Recovery.view,
                                                                     rc.Recovery.body, rc.Recovery.call, rc.Recovery.refused, rc.Recovery.navigate)

    def link(self):
        return next(s for s in self.view()['recovery']['stages'] if s['key'] == 'link')

    def uart(self, **kw):
        return dict({'seen': True, 'state': 'OK', 'age_s': 0.1, 'ok': True, 'epoch': 0}, **kw)

    def test_old_driver_is_unknown_not_ok(self):
        self.report(uart=None)
        self.assertEqual(self.link()['state'], 'unknown'); self.assertIn('UNKNOWN', self.link()['text'])
        self.assertEqual(self.call(body=self.body())[0], 202)              # 알림이 없는 옛 드라이버에는 새 차단을 만들지 않는다(기존 검사는 유지)

    def test_driver_fault_blocks(self):
        old = self.body()
        for bad in (self.uart(ok=False, state='MCU_NOT_READY'), self.uart(ok=False, age_s=9.0)):
            self.report(uart=bad)
            self.assertEqual(self.link()['state'], 'wait')
            self.assertIsNone(self.view()['recovery']['session_id'])
            self.refused(old, 'driver_not_ready')
        self.report(uart=self.uart(epoch=1))
        self.refused(old, 'recovery_session_changed')                       # 이상이 지나간 뒤에도 전에 본 화면은 무효
        self.assertEqual(self.call(body=self.body())[0], 202)
        self.report(uart=self.uart(ok=False, state='INHIBITED x', epoch=2))
        self.assertIsNone(self.f._nav_live_check('R'))                       # 접수한 요청도 Agent에 가지 않는다

    def test_map_identity(self):
        self.report()
        self.f.robots['R']['state']['localization']['inputs'].update(map_digest='d1', map_ok=True)
        old = self.body()
        self.f.robots['R']['state']['localization']['inputs'].update(map_ok=False)
        self.refused(old, 'robot_map_mismatch')
        self.f.robots['R']['state']['localization']['inputs'].update(map_ok=True, map_digest='d2')
        self.refused(old, 'recovery_session_changed')
        self.assertEqual(self.call(body=self.body())[0], 202)

    def test_server_restart_drops_pending_requests(self):
        self.assertEqual(self.call(body=self.body())[0], 202)
        self.assertIsNotNone(self.f._nav_live_check('R'))
        f2 = type(self.f)(self.db, self.f.cfg); f2.map_registry = self.reg          # 같은 DB로 새 서버
        self.assertIsNotNone(f2._nav_load('R').get('pose_check'))                     # 기록은 남지만
        self.assertIsNone(f2._nav_live_check('R'))                                    # 전달하지 않는다

    def manual(self):
        self.f.check_point = lambda *a, **k: (True, None, {})
        st, d = self.call(body={'action': 'INITIAL_POSE', 'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'epoch': self.epoch})
        self.assertEqual(st, 202, d)
        return self.f._nav_load('R')['initial_pose']

    def delivered(self, f=None):
        return (f or self.f).navigation_for_agent('R')['initial_pose']

    def test_unapplied_pose_withheld_after_authority_change(self):
        p = self.manual()
        self.assertEqual(self.delivered()['seq'], p['seq'])                          # 양성 대조
        self.f.lease_action('R', rc.OPER, 'release', None)
        self.assertIsNone(self.delivered())
        self.f.lease_action('R', rc.OPER, 'acquire', 300)
        self.assertIsNone(self.delivered())                                          # 같은 사람이 다시 잡아도 되살아나지 않는다
        self.report(seq=p['seq'])                                                    # 이미 적용된 것은 그대로(알림 재전송용)
        self.assertEqual(self.delivered()['seq'], p['seq'])

    def test_unapplied_pose_withheld_after_server_restart(self):
        self.manual()
        f2 = type(self.f)(self.db, self.f.cfg); f2.map_registry = self.reg
        f2.robots['R'] = dict(self.f.robots['R'])                                    # 저장된 로봇 상태 그대로
        self.assertIsNone(self.delivered(f2))


if __name__ == '__main__':
    unittest.main()
