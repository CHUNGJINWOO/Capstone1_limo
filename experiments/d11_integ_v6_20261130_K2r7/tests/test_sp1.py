"""SP1 단위 시험(ROS 없음, 'unit'): 안전 증거 없이 승인이 열리지 않고, 구동 중에도 확인되며, 복구가 자동 재구동으로 이어지지 않는지.
실행: python3 -s -B tests/test_sp1.py. 실제 DDS·SROS2·Edge Gate·Watchdog·바퀴는 이 시험에 없다(virtual_network 시험 몫)."""
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

CAND = Path(__file__).resolve().parents[1] / 'candidate'
sys.path[:0] = [str(Path(__file__).resolve().parent), str(CAND / 'gate'), str(CAND / 'edge_link'), str(CAND / 'clock_sync')]
import test_d5_unit as u                                                    # noqa: E402
import safety_profile as sp                                                 # noqa: E402
import safety_evidence as se                                                # noqa: E402
from goal_gate_core import (ACTIVE, CANCELING, IDLE, GoalGate, Policy)      # noqa: E402

REAL_DECLARED = {'edge_profile': 'real_drive', 'edge_chrony': 'chronyc', 'central_chrony': 'chronyc', 'filter': 'latest',
                 'session_id': 'ck1', 'age_s': 0.3}


def real_state(**edge):
    return u.state(edge={'declared': dict(REAL_DECLARED), **edge})


def arm(gate, state, t=1.0):
    gate.update(state, t)
    out = gate.arm_request('admin', 'c1', t)
    out += gate.update(state, t + 4.0)          # arm_timeout 뒤 거부 사유 확정
    return str(out)


def activate(gate, state, t=1.0):
    gate.update(state, t)
    gate.arm_request('admin', 'c1', t)
    assert gate.arm is not None, gate.last_reject
    a = gate.request(u.req(), t)
    assert [x[0] for x in a] == ['result', 'plan'], a
    gate.on_path(a[-1][1], True, u.path(), t)
    assert gate.state == ACTIVE
    return a[-1][1]


class ProfileTest(unittest.TestCase):
    def test_default_is_real_drive(self):
        self.assertEqual(Policy().profile, 'real_drive')
        g = GoalGate()
        self.assertIn('EDGE_PROFILE_MISMATCH', arm(g, u.state()))            # mock 증거로는 직접 실행한 기본 게이트가 열리지 않는다
        self.assertIsNone(g.arm)
        g = GoalGate()
        arm(g, real_state())
        self.assertIsNotNone(g.arm, g.last_reject)

    def test_unknown_profile_fails(self):
        for name in ('', 'Mock', 'real', 'off'):
            with self.assertRaises(ValueError):
                GoalGate(Policy(profile=name))

    def test_no_drive_profiles_never_arm(self):
        for name, s in (('development', u.state()), ('real_no_drive', real_state())):
            g = GoalGate(Policy(profile=name))
            self.assertIn('PROFILE_NO_DRIVE:' + name, arm(g, s))
            self.assertIsNone(g.arm)
            self.assertFalse(g.authority()['authorize'])
            self.assertIn('mapping_rejected', str(g.mapping_op('start', 5.0)))
            self.assertIn('PROFILE_NO_DRIVE', str(g.request(u.req('n'), 5.0)))
        view = GoalGate(Policy(profile='real_no_drive'))
        view.update(real_state(), 1.0)
        self.assertEqual(view.snapshot()['safety_profile']['evidence']['watchdog'], 'OK')   # 점검용 표시는 유지

    def test_sim_time_mismatch(self):
        for name, sim in (('mock', True), ('real_drive', True), ('mock', None)):
            s = real_state() if name == 'real_drive' else u.state()
            s['sim_time'] = sim
            g = GoalGate(Policy(profile=name))
            self.assertIn('PROFILE_SIM_MISMATCH', arm(g, s))
            self.assertIsNone(g.arm)

    def test_real_drive_needs_real_clock_sources(self):
        for over in ({'edge_chrony': 'synthetic'}, {'central_chrony': 'synthetic'}, {'filter': 'interval'}):
            g = GoalGate()
            self.assertIn('EDGE_CLOCK_SOURCE_NOT_REAL', arm(g, u.state(edge={'declared': {**REAL_DECLARED, **over}})), over)
            self.assertIsNone(g.arm)

    def test_launch_cannot_disable_required(self):
        for name, sim in (('real_drive', False), ('real_no_drive', False), ('mock', False)):
            self.assertEqual(sp.resolve_launch(name, sim, {})[1:], (True, True))
            for key in ('supervision', 'clock_sync', 'require_safety_status'):
                with self.assertRaises(ValueError):
                    sp.resolve_launch(name, sim, {key: 'false'})
            with self.assertRaises(ValueError):
                sp.resolve_launch(name, not sim, {})
        with self.assertRaises(ValueError):
            sp.resolve_launch('gazebo', True, {'require_safety_status': 'false'})
        with self.assertRaises(ValueError):
            sp.resolve_launch('mock', False, {'supervision': 'no'})
        self.assertEqual(sp.resolve_launch('development', True, {})[1:], (False, False))

    def test_gazebo_requires_sim_clock_and_safety(self):
        p = Policy(profile='gazebo')
        for edge, want in (({'sim_clock': None}, 'EDGE_SIM_CLOCK_MISSING'), ({'sim_clock': {'age_s': 5.0}}, 'EDGE_SIM_CLOCK_MISSING'),
                           ({'sim_clock': {'age_s': 0.1}, 'safety': None}, 'EDGE_SAFETY_STATUS_STALE'),
                           ({'sim_clock': {'age_s': 0.1}, 'clock': {'ok': False, 'reason': 'X'}}, 'EDGE_CLOCK_SYNC:X')):
            s = u.state(edge=edge)
            s['sim_time'] = True
            g = GoalGate(p)
            self.assertIn(want, arm(g, s), edge)
        s = u.state(edge={'sim_clock': {'age_s': 0.1}, 'watchdog': None, 'declared': None, 'edge_gate_watch': None, 'clock': None})
        s['sim_time'] = True
        g = GoalGate(p)
        arm(g, s)
        self.assertIsNotNone(g.arm, g.last_reject)


def cases():
    """(이름, edge 덮어쓰기, 기대 코드 접두). mock 프로파일 기준."""
    S, W = u.safety, u.watchdog
    gw = u.evidence()['edge_gate_watch']
    dc = u.evidence()['declared']
    out = [('clock_missing', {'clock': None}, 'EDGE_CLOCK_SYNC:MISSING'),
           ('clock_bad', {'clock': {'ok': False, 'reason': 'X'}}, 'EDGE_CLOCK_SYNC:X'),
           ('safety_missing', {'safety': None}, 'EDGE_SAFETY_STATUS_STALE'),
           ('watchdog_missing', {'watchdog': None}, 'EDGE_WATCHDOG_STATUS_STALE'),
           ('gate_watch_missing', {'edge_gate_watch': None}, 'EDGE_GATE_WATCH_UNVERIFIED'),
           ('declared_missing', {'declared': None}, 'EDGE_PROFILE_UNDECLARED')]
    for over, want in (({'age_s': 1.5}, 'EDGE_SAFETY_STATUS_STALE'), ({'age_s': -1}, 'EDGE_SAFETY_STATUS_STALE'),
                       ({'age_s': None}, 'EDGE_SAFETY_STATUS_STALE'), ({'age_s': float('nan')}, 'EDGE_SAFETY_STATUS_STALE'),
                       ({'publishers': 2}, 'EDGE_SAFETY_STATUS_PUBLISHERS'), ({'state': 'STALL_LATCHED'}, 'EDGE_SAFETY_BLOCKED'),
                       ({'safety_state': 'LATCHED'}, 'EDGE_SAFETY_BLOCKED'), ({'cmd_blocked': None}, 'EDGE_SAFETY_BLOCKED'),
                       ({'fault_latched': True}, 'EDGE_SAFETY_BLOCKED'), ({'boot_id': None}, 'EDGE_SAFETY_CONTRACT_INCOMPLETE'),
                       ({'fault_epoch': True}, 'EDGE_SAFETY_CONTRACT_INCOMPLETE'), ({'fault_epoch_pending': 1}, 'EDGE_SAFETY_CONTRACT_INCOMPLETE'),
                       ({'status_seq': None}, 'EDGE_SAFETY_CONTRACT_INCOMPLETE'), ({'order_ok': False}, 'EDGE_SAFETY_EVIDENCE_ORDER'),
                       ({'require_operator_unlatch': False}, 'EDGE_SAFETY_UNSAFE_CONFIG'), ({'enable_auto_reverse': True}, 'EDGE_SAFETY_UNSAFE_CONFIG'),
                       ({'cmd_input': None}, 'EDGE_SAFETY_INPUT_NOT_BOUND'),
                       ({'cmd_input': {'state': 'BOUND', 'allowed': ['fleet_motion_watchdog', 'x']}}, 'EDGE_SAFETY_INPUT_NOT_BOUND'),
                       ({'cmd_input': {'state': 'SECOND_WRITER', 'allowed': ['fleet_motion_watchdog']}}, 'EDGE_SAFETY_INPUT_NOT_BOUND')):
        out.append(('safety_%s' % over, {'safety': S(**over)}, want))
    for over, want in (({'age_s': 0.7}, 'EDGE_WATCHDOG_STATUS_STALE'), ({'publishers': 0}, 'EDGE_WATCHDOG_STATUS_PUBLISHERS'),
                       ({'boot_id': ''}, 'EDGE_WATCHDOG_CONTRACT_INCOMPLETE'), ({'trips': None}, 'EDGE_WATCHDOG_CONTRACT_INCOMPLETE'),
                       ({'order_ok': False}, 'EDGE_WATCHDOG_EVIDENCE_ORDER'), ({'state': 'LOCKED'}, 'EDGE_WATCHDOG_NOT_AUTHORIZED'),
                       ({'state': 'FAILSAFE'}, 'EDGE_WATCHDOG_NOT_AUTHORIZED'), ({'ready_to_submit': False}, 'EDGE_WATCHDOG_NOT_AUTHORIZED'),
                       ({'shutting_down': True}, 'EDGE_WATCHDOG_NOT_AUTHORIZED'), ({'shutting_down': None}, 'EDGE_WATCHDOG_NOT_AUTHORIZED')):
        out.append(('watchdog_%s' % over, {'watchdog': W(**over)}, want))
    for over, want in (({'topic': ''}, 'EDGE_GATE_NOT_WATCHING'), ({'topic': '/other'}, 'EDGE_GATE_NOT_WATCHING'),
                       ({'timeout_ms': 0}, 'EDGE_GATE_NOT_WATCHING'), ({'timeout_ms': 5000}, 'EDGE_GATE_NOT_WATCHING'),
                       ({'timeout_ms': None}, 'EDGE_GATE_NOT_WATCHING'), ({'edge_boot_id': '6'}, 'EDGE_GATE_WATCH_OLD_BOOT'),
                       ({'age_s': 3.5}, 'EDGE_GATE_WATCH_UNVERIFIED')):
        out.append(('gate_%s' % over, {'edge_gate_watch': {**gw, **over}}, want))
    for over, want in (({'edge_profile': 'real_drive'}, 'EDGE_PROFILE_MISMATCH'), ({'edge_profile': None}, 'EDGE_PROFILE_MISMATCH'),
                       ({'age_s': 4.0}, 'EDGE_PROFILE_UNDECLARED')):
        out.append(('declared_%s' % over, {'declared': {**dc, **over}}, want))
    return out


class EvidenceTest(unittest.TestCase):
    def test_each_missing_or_bad_evidence_blocks_approval(self):
        for name, edge, want in cases():
            g = GoalGate(Policy(profile='mock'))
            self.assertIn(want, arm(g, u.state(edge=edge)), name)
            self.assertIsNone(g.arm, name)
            self.assertFalse(g.authority()['authorize'], name)
            self.assertIn(want, str(g.request(u.req('x'), 6.0)), name)

    def test_each_loss_during_driving_cancels_and_never_resumes(self):
        for name, edge, want in cases():
            g = GoalGate(Policy(profile='mock'))
            token = activate(g, u.state())
            g.s = u.state(edge=edge)
            self.assertFalse(g.authority()['authorize'], name)              # 주기 처리 전에도 권한은 발급되지 않는다
            a = g.update(u.state(edge=edge), 1.1)
            self.assertIn('cancel_nav', [x[0] for x in a], name)
            self.assertIn(want, g.last_invalidation, name)
            self.assertIsNone(g.arm, name)
            g.on_nav_result(token, 'CANCELED', 1.2)
            for t in (1.3, 2.0, 30.0):                                      # 증거가 돌아와도 새 요청 없이는 아무것도 보내지 않는다
                a = g.update(u.state(), t)
                self.assertNotIn('send_nav', [x[0] for x in a], name)
                self.assertIsNone(g.arm, name)
                self.assertFalse(g.authority()['authorize'], name)
            self.assertEqual(g.state, IDLE, name)

    def test_legacy_flags_cannot_remove_requirements(self):
        edge = {'safety': None, 'safety_required': False, 'clock': None, 'clock_required': False}
        g = GoalGate(Policy(profile='mock'))
        self.assertIn('EDGE_CLOCK_SYNC:MISSING', arm(g, u.state(edge=edge)))
        self.assertIsNone(g.arm)

    def test_state_age_is_added_to_evidence_age(self):
        g = GoalGate(Policy(profile='mock'))
        arm(g, u.state(edge={'age_s': 0.5, 'watchdog': u.watchdog(age_s=0.2)}))
        self.assertIsNone(g.arm)
        self.assertIn('EDGE_WATCHDOG_STATUS_STALE', g.last_reject)

    def test_safety_generation_change_invalidates_old_approval(self):
        dc = u.evidence()['declared']
        for edge in ({'watchdog': u.watchdog(trips=1)}, {'watchdog': u.watchdog(boot_id='wd2')},
                     {'safety': u.safety(boot_id='sg2')}, {'safety': u.safety(fault_epoch=2)},
                     {'declared': {**dc, 'session_id': 'ck2'}}):
            g = GoalGate(Policy(profile='mock'))
            token = activate(g, u.state())
            g.s = u.state(edge=edge)
            self.assertFalse(g.authority()['authorize'], edge)
            g.update(u.state(edge=edge), 1.1)
            self.assertEqual(g.last_invalidation, 'SAFETY_GENERATION_CHANGED', edge)
            self.assertIsNone(g.arm)
            g.on_nav_result(token, 'CANCELED', 1.2)
            g.update(u.state(edge=edge), 1.3)
            self.assertIsNone(g.arm)
            g.arm_request('admin', 'c1', 1.4)                       # 새 승인만 새 세대에서 열린다
            self.assertIsNotNone(g.arm, g.last_reject)

    def test_generation_change_during_planning(self):
        g = GoalGate(Policy(profile='mock'))
        g.update(u.state(), 1.0)
        g.arm_request('admin', 'c1', 1.0)
        a = g.request(u.req(), 1.0)
        g.s = u.state(edge={'watchdog': u.watchdog(trips=3)})
        out = g.on_path(a[-1][1], True, u.path(), 1.1)
        self.assertNotIn('send_nav', [x[0] for x in out])
        self.assertIn('SAFETY_GENERATION_CHANGED', str(out))


class ReadinessTest(unittest.TestCase):
    def test_new_approval_needs_empty_not_ready(self):
        for value, want in ((['icp'], 'EDGE_SAFETY_NOT_READY:icp'), (None, 'EDGE_SAFETY_CONTRACT_INCOMPLETE')):
            g = GoalGate(Policy(profile='mock'))
            self.assertIn(want, arm(g, u.state(edge={'safety': u.safety(not_ready=value)})))
            self.assertIsNone(g.arm)
        g = GoalGate(Policy(profile='mock'))
        g.update(u.state(), 1.0)
        g.arm_request('admin', 'c1', 1.0)
        g.s = u.state(edge={'safety': u.safety(not_ready=['icp'])})
        self.assertIn('EDGE_SAFETY_NOT_READY:icp', str(g.request(u.req(), 1.1)))

    def test_rearm_press_during_stall_pending_keeps_arm_and_goal(self):
        g = GoalGate(Policy(profile='mock'))
        activate(g, u.state())
        arm_id = g.arm.arm_id
        pending = u.state(edge={'safety': u.safety(state='STALL_PENDING')})
        g.update(pending, 1.1)
        self.assertIn('ALREADY_ARMED', str(g.arm_request('admin', 'c1', 1.1)))
        g.update(pending, 1.2)
        self.assertEqual((g.arm.arm_id, g.state, g.authority()['authorize']), (arm_id, ACTIVE, True))


class MappingReadinessTest(unittest.TestCase):
    def start(self, **state):
        g = GoalGate(Policy(profile='mock'))
        g.update(u.state(), 1.0)
        g.arm_request('admin', 'c1', 1.0)
        assert g.arm is not None, g.last_reject
        g.s = u.state(**state)
        return g, str(g.mapping_op('start', 1.1))

    def test_mapping_start_needs_live_map_and_valid_tf(self):
        base = u.state()['map']
        saved = type(base)('saved-1', 'v1', base.grid, False, 'h')
        for over, want in ((dict(localization={'ok': False, 'reason': 'TF_STALE'}), 'LOCALIZATION_INVALID:TF_STALE'),
                           (dict(localization={'age_s': 5.0}), 'LOCALIZATION_INVALID'), (dict(map=None), 'MAP_UNAVAILABLE'),
                           (dict(map=saved), 'MAPPING_NEEDS_LIVE_MAP')):
            g, out = self.start(**over)
            if over.get('map') is saved:     # [V6] 허가 없이 승인한 뒤 저장 지도가 오면 주행 승인 검사에서 먼저 거부된다
                want_full = 'DRIVE_NOT_AUTHORIZED:MAP_PERMIT_REQUIRED'
            else:
                want_full = 'MAPPING_NOT_READY:' + want
            self.assertIn(want_full, out, over)
            self.assertEqual(g.mapping, 'IDLE')
        g, out = self.start()
        self.assertEqual(g.mapping, 'RUNNING', out)


def gate_msg(seq=1, **over):
    return {**{'not_ready': [], 'contract_version': 'gate-status/1.2-sim', 'status_seq': seq, 'published_mono_ns': 10**9 + seq, 'host_boot_id': 'edgehost',
               'boot_id': 'g1', 'gate_boot_id': 'g1', 'state': 'NORMAL', 'safety_state': 'NORMAL', 'cmd_blocked': False,
               'fault_latched': False, 'fault_epoch': 1, 'fault_epoch_pending': 0, 'require_operator_unlatch': True,
               'enable_auto_reverse': False, 'cmd_input': {'state': 'BOUND', 'allowed': ['fleet_motion_watchdog']}}, **over}


class CollectorTest(unittest.TestCase):
    def test_safety_order_latches(self):
        for bad, want in ((gate_msg(2, boot_id='g2', gate_boot_id='g2'), 'BOOT_CHANGED'), (gate_msg(1), 'SEQUENCE_OR_CONTRACT_INVALID'),
                          (gate_msg(2, fault_epoch=0), 'FAULT_EPOCH_REGRESSED'), (gate_msg(2, host_boot_id='other'), 'SEQUENCE_OR_CONTRACT_INVALID')):
            c = se.SafetyStatus()
            c.feed(gate_msg(1), 1.0)
            self.assertTrue(c.snapshot(1.1, 1)['order_ok'])                  # Edge 호스트 ID가 이 PC와 달라도 정상
            c.feed(bad, 2.0)
            c.feed(gate_msg(50), 3.0)
            s = c.snapshot(3.0, 1)
            self.assertEqual((s['order_ok'], s['order_problem']), (False, want))

    def test_safety_empty_and_age(self):
        c = se.SafetyStatus()
        self.assertIsNone(c.snapshot(1.0, 1))
        c.feed(['x'], 1.0)
        self.assertIsNone(c.snapshot(1.0, 1))
        c.feed(gate_msg(1), 1.0)
        self.assertEqual(c.snapshot(3.0, 1)['age_s'], 2.0)

    def test_watchdog_replay_and_old_boot(self):
        w = se.WatchdogStatus()
        msg = {'state': 'MOTION_AUTHORIZED', 'boot_id': 'a', 'trips': 0, 'ready_to_submit': True, 'shutting_down': False, 't': 100.0}
        w.feed(msg, 1.0)
        w.feed(msg, 5.0)                                                    # 같은 발행 시각: 새 증거가 아니다
        s = w.snapshot(5.0, 1)
        self.assertEqual((s['age_s'], s['order_problem']), (4.0, 'TIME_NOT_INCREASING'))
        w = se.WatchdogStatus()
        w.feed(msg, 1.0)
        w.feed({**msg, 'boot_id': 'b', 't': 101.0}, 1.2)
        self.assertTrue(w.snapshot(1.2, 1)['order_ok'])                     # 정상 재시작은 게이트의 세대 검사 몫
        w.feed({**msg, 't': 102.0}, 1.4)
        self.assertEqual(w.snapshot(1.4, 1)['order_problem'], 'OLD_BOOT_REAPPEARED')
        w = se.WatchdogStatus()
        w.feed({k: v for k, v in msg.items() if k != 't'}, 1.0)
        self.assertIsNone(w.snapshot(1.0, 1))

    def test_edge_gate_watch_bound_to_boot(self):
        g = se.EdgeGateWatch()
        g.accept('/t', 600, 7, 8, 1.0)
        g.accept('/t', 600, None, None, 1.0)
        self.assertIsNone(g.snapshot(1.0))
        g.accept('/t', 600, 7, 7, 1.0)
        self.assertEqual(g.snapshot(2.0), {'topic': '/t', 'timeout_ms': 600, 'edge_boot_id': '7', 'age_s': 1.0})

    def test_declared_only_from_accepted_health(self):
        import clock_link
        import json
        key = os.urandom(48)
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / 'c.json'
            f.write_text('{}')
            m = clock_link.ClockMonitorThread('limo-01', key, clock_link.ChronySource('synthetic:%s' % f, True))
            line, bias = clock_link.ChronySource('synthetic:%s' % f, True).sample()

            def msg(seq, k=key, profile='mock', session='s1'):
                return clock_link.health_message('edge', 'limo-01', 'b' * 32, session, seq, line, bias, k,
                                                 {'edge_profile': profile, 'edge_chrony': 'synthetic'})
            m.on_edge_health(msg(5, os.urandom(48), 'real_drive'), time.monotonic_ns())     # 4C: 수신 시각은 인자
            self.assertIsNone(m.declared_snapshot(time.monotonic_ns()))     # 다른 키
            m.on_edge_health(msg(5), time.monotonic_ns())
            got = m.declared_snapshot(time.monotonic_ns())
            self.assertEqual((got['edge_profile'], got['central_chrony'], got['filter']), ('mock', 'synthetic', 'latest'))
            tampered = json.loads(msg(6))
            tampered['edge_profile'] = 'real_drive'
            m.on_edge_health(json.dumps(tampered), time.monotonic_ns())     # 서명 뒤 변조
            m.on_edge_health(msg(4, profile='real_drive'), time.monotonic_ns())     # 옛 순번
            self.assertEqual(m.declared_snapshot(time.monotonic_ns())['edge_profile'], 'mock')


if __name__ == '__main__':
    unittest.main()
