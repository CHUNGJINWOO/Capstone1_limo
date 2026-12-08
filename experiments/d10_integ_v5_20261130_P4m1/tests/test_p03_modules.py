# [사본] d5_p03_clock_20261128_G4h1/tests/test_p03_clock_suite.py — 모듈 경로만 통합 후보로 바꿈(시험 내용 동일).
#!/usr/bin/env python3
"""D5 P0-3 시계 동기화·신선도 최종 감사 단위·장애 합성 시험 (총 21종).

보존 항목(test_01~06): 기존 6개 합성 시험
감사 추가 항목(test_07~21):
  - 정확히 20_000_000 ns 경계, 홀수 나노초 RTT 올림, 센서 최악 Age(e2e_age_worst_ns)
  - Edge가 Central을 시간 기준으로 사용할 때 Reference ID + IP 신원 검증
  - chronyd 무응답 vs Edge Health 종료 vs Central SyncMonitor 무음 종료/hang 독립 검출
  - 로봇별 키/ID 분리 및 probe_nonce·central_session_id 재생 공격 방어
  - Decimal 정밀 파싱 및 Probe/chrony system_time 이중 합산 방지
  - 재동기화 후 기존 Lease·승인·명령 자동 재사용 0건 및 최종 Mock 바퀴 0 차단
"""
import secrets
import sys
import unittest
from pathlib import Path

CANDIDATE_ROOT = Path(__file__).resolve().parents[1] / 'candidate'     # [통합] 통합 후보의 모듈을 시험한다
sys.path.insert(0, str(CANDIDATE_ROOT / 'clock_sync'))
sys.path.insert(0, str(Path(__file__).resolve().parent / 'p03_reference'))

from chrony_parser import ChronyParseError, SyncMode, ipv4_to_chrony_ref_id, parse_chronyc_csv  # noqa: E402
from sync_monitor import (  # noqa: E402
    GazeboSimClockContract,
    SyncConfig,
    SyncMonitor,
    sign_clock_health,
)
from safety_bridge import ClockSafetyBridge  # noqa: E402

sys.path.insert(0, str(CANDIDATE_ROOT / 'edge_link'))
sys.path.insert(0, str(CANDIDATE_ROOT / 'central'))
from d2_staging_guard import Config as GuardConfig, StagingGuard  # noqa: E402
from central_core import Fence                                    # noqa: E402


def make_csv(ref_id='64637B7E', ref_ip='TAILSCALE_IP', stratum=3, ref_time=1795850000.0,
             sys_time=0.0, last_off=0.0, rms_off=0.0001, freq=5.0, resid=0.01,
             skew=0.1, root_delay=0.002, root_disp=0.0005, upd=16.0, leap='Normal') -> str:
    return (f'{ref_id},{ref_ip},{stratum},{ref_time:.6f},{sys_time:.9f},{last_off:+.9f},'
            f'{rms_off:.9f},{freq:.3f},{resid:+.3f},{skew:.3f},{root_delay:.9f},{root_disp:.9f},'
            f'{upd:.1f},{leap}')


class VirtualHost:
    def __init__(self, wall_ns: int, mono_ns: int = 1_000_000_000_000, drift_ppm: float = 0.0):
        self.wall_ns = wall_ns
        self.mono_ns = mono_ns
        self.boottime_ns = mono_ns
        self.drift_ppm = drift_ppm

    def advance(self, dt_ns: int) -> None:
        drift = int(dt_ns * (self.drift_ppm * 1e-6))
        self.wall_ns += dt_ns + drift
        self.mono_ns += dt_ns + drift
        self.boottime_ns += dt_ns + drift

    def jump_wall(self, delta_ns: int) -> None:
        self.wall_ns += delta_ns

    def suspend(self, sleep_ns: int) -> None:
        self.boottime_ns += sleep_ns
        self.wall_ns += sleep_ns


def feed_pair(mon: SyncMonitor, central: VirtualHost, edge: VirtualHost,
              c_seq: int, e_seq: int, rtt_ns: int = 2_000_000,
              c_boot='c-boot-1', e_boot='101', c_sess='c-s1', e_sess='e-s1',
              c_csv: str = None, e_csv: str = None, sign_key: bytes = None,
              asymmetric_forward_ns: int = None, robot_id: str = 'limo-01'):
    key = sign_key if sign_key is not None else mon.auth_key
    c_wall = central.wall_ns
    c_mono = central.mono_ns
    c_msg = sign_clock_health({
        'role': 'central', 'robot_id': robot_id, 'sender_id': 'central_net',
        'boot_id': c_boot, 'session_id': c_sess,
        'seq': c_seq, 'wall_ns': c_wall, 'mono_ns': c_mono, 'boottime_ns': central.boottime_ns,
        'chrony_csv': c_csv or make_csv(ref_id='5BBD5B9D', ref_ip='91.189.91.157', stratum=2,
                                        ref_time=c_wall / 1e9 - 5.0, sys_time=0.0, root_delay=0.010, root_disp=0.001),
    }, key)
    e_msg = sign_clock_health({
        'role': 'edge', 'robot_id': robot_id, 'sender_id': 'edge_clock',
        'boot_id': e_boot, 'session_id': e_sess,
        'seq': e_seq, 'wall_ns': edge.wall_ns, 'mono_ns': edge.mono_ns, 'boottime_ns': edge.boottime_ns,
        'chrony_csv': e_csv or make_csv(ref_id='64637B7E', ref_ip='TAILSCALE_IP', stratum=3,
                                        ref_time=edge.wall_ns / 1e9 - 2.0, sys_time=0.0, root_delay=0.011, root_disp=0.0012),
    }, key)
    r1 = mon.update_central(c_msg, c_mono)
    r2 = mon.update_edge_health(e_msg, c_mono)
    req = mon.issue_probe(c_mono, c_wall)
    fwd = rtt_ns // 2 if asymmetric_forward_ns is None else asymmetric_forward_ns
    rev = max(0, rtt_ns - fwd)
    t2_e_wall = edge.wall_ns + fwd
    t2_e_mono = edge.mono_ns + fwd
    t3_e_wall = t2_e_wall + 100_000
    t3_e_mono = t2_e_mono + 100_000
    t4_c_mono = c_mono + fwd + 100_000 + rev
    t4_c_wall = c_wall + fwd + 100_000 + rev
    rep = sign_clock_health({
        'robot_id': robot_id,
        'central_session_id': req['central_session_id'],
        'seq': req['seq'],
        'probe_nonce': req['probe_nonce'],
        'boot_id': e_boot,
        't2_e_wall_ns': t2_e_wall, 't2_e_mono_ns': t2_e_mono,
        't3_e_wall_ns': t3_e_wall, 't3_e_mono_ns': t3_e_mono,
    }, key)
    r3 = mon.on_probe_reply(rep, t4_c_mono, t4_c_wall)
    return r1, r2, r3, t4_c_mono


class TestP03ClockSuite(unittest.TestCase):
    def setUp(self):
        # 매 실행마다 임시 키를 생성하며 파일·로그에 남기지 않는다.
        self.key = secrets.token_bytes(32)
        self.other_key = secrets.token_bytes(32)

    # ---- 기존 6개 합성 시험 보존 ----
    def test_01_preserved_existing_guard_blocks_unknown_or_excess(self):
        guard = StagingGuard(GuardConfig(assume_synced=False))
        guard.on_heartbeat(1.0, 1_000_000_000, boot_id=1, edge_state=1)
        self.assertFalse(guard.connected)
        self.assertEqual(guard.clock_problem(), 'CLOCK_OFFSET_UNKNOWN')
        guard.clock_offset_ns = 15_000_000
        guard.clock_uncertainty_ns = 6_000_000
        guard.on_heartbeat(1.1, 1_100_000_000, boot_id=1, edge_state=1)
        self.assertFalse(guard.connected)
        self.assertEqual(guard.clock_problem(), 'CLOCK_OFFSET_EXCEEDS_LIMIT')

    def test_02_preserved_existing_fence_future_and_non_monotonic(self):
        fence = Fence()
        c_wall = 1_795_850_000_000_000_000
        fence.edge_state({'session_id': 's1', 'epoch': 1, 'since_ns': c_wall - 1_000_000, 'connected': True, 'boot_id': 'b1'})
        self.assertEqual(fence.accept('scan', c_wall + 25_000_000, c_wall, 250_000_000), 'FUTURE')

        fence2 = Fence()
        fence2.edge_state({'session_id': 's2', 'epoch': 1, 'since_ns': c_wall - 1_000_000, 'connected': True, 'boot_id': 'b1'})
        self.assertIsNone(fence2.accept('scan', c_wall + 100_000_000, c_wall + 100_000_000, 250_000_000))
        self.assertEqual(fence2.accept('scan', c_wall + 90_000_000, c_wall + 150_000_000, 250_000_000), 'NON_MONOTONIC')

    def test_03_preserved_drift_accumulation_and_ttl_expiry(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000, drift_ppm=500.0)
        mon = SyncMonitor(SyncConfig(max_health_age_s=2.0), self.key)
        _, _, _, t_now = feed_pair(mon, central, edge, 1, 1, rtt_ns=1_000_000)
        self.assertTrue(mon.evaluate(t_now).ok)
        self.assertEqual(mon.evaluate(t_now + 2_100_000_000).reason, 'CENTRAL_HEALTH_EXPIRED')

        tripped = None
        for sec in range(2, 60):
            central.advance(1_000_000_000); edge.advance(1_000_000_000)
            _, _, _, t_now = feed_pair(mon, central, edge, sec, sec, rtt_ns=1_000_000)
            dec = mon.evaluate(t_now)
            if not dec.ok:
                tripped = (sec, dec.reason)
                break
        self.assertEqual(tripped[1], 'CLOCK_OFFSET_EXCEEDS_LIMIT')

    def test_04_preserved_derp_handover_rtt_uncertainty(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(), self.key)
        _, _, _, t1 = feed_pair(mon, central, edge, 1, 1, rtt_ns=4_000_000)
        self.assertTrue(mon.evaluate(t1).ok)
        central.advance(500_000_000); edge.advance(500_000_000)
        _, _, _, t2 = feed_pair(mon, central, edge, 2, 2, rtt_ns=60_000_000)
        dec = mon.evaluate(t2)
        self.assertFalse(dec.ok)
        self.assertEqual(dec.reason, 'CLOCK_OFFSET_EXCEEDS_LIMIT')

    def test_05_preserved_edge_clock_step_jump_detected(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(), self.key)
        feed_pair(mon, central, edge, 1, 1)
        central.advance(100_000_000); edge.advance(100_000_000)
        edge.jump_wall(25_000_000)
        _, r2, _, t2 = feed_pair(mon, central, edge, 2, 2)
        self.assertEqual(r2, 'EDGE_WALL_STEP_JUMP')
        self.assertEqual(mon.evaluate(t2).latched_fault, 'EDGE_WALL_STEP_JUMP')

    def test_06_preserved_monotonic_echo_token_immune_to_wall_jump(self):
        limo = VirtualHost(1_000_000_000_000)
        token_issued = limo.mono_ns
        limo.jump_wall(-3_600_000_000_000)
        limo.advance(120_000_000)
        self.assertEqual(limo.mono_ns - token_issued, 120_000_000)

    # ---- 추가·최종 감사 시험 ----
    def test_07_20ms_boundary_strict_and_exact_20000000ns(self):
        c_wall = 1_795_850_000_000_000_000
        c_csv = make_csv(ref_id='5BBD5B9D', sys_time=0.0, root_delay=0.0, root_disp=0.0, skew=0.0, resid=0.0, ref_time=c_wall / 1e9)

        # 정확히 20_000_000 ns (RTT=0, disp=0) → PASS
        central = VirtualHost(c_wall)
        edge_exact = VirtualHost(c_wall + 20_000_000)
        mon = SyncMonitor(SyncConfig(), self.key)
        e_csv = make_csv(ref_id='64637B7E', sys_time=0.0, root_delay=0.0, root_disp=0.0, skew=0.0, resid=0.0, ref_time=edge_exact.wall_ns / 1e9)
        _, _, _, t1 = feed_pair(mon, central, edge_exact, 1, 1, rtt_ns=0, c_csv=c_csv, e_csv=e_csv)
        dec1 = mon.evaluate(t1)
        self.assertTrue(dec1.ok, dec1)
        self.assertEqual(dec1.worst_abs_error_ns, 20_000_000)

        # 20_000_001 ns → FAIL
        mon2 = SyncMonitor(SyncConfig(), self.key)
        edge_over = VirtualHost(c_wall + 20_000_001)
        e_csv2 = make_csv(ref_id='64637B7E', sys_time=0.0, root_delay=0.0, root_disp=0.0, skew=0.0, resid=0.0, ref_time=edge_over.wall_ns / 1e9)
        _, _, _, t2 = feed_pair(mon2, central, edge_over, 1, 1, rtt_ns=0, c_csv=c_csv, e_csv=e_csv2)
        self.assertEqual(mon2.evaluate(t2).reason, 'CLOCK_OFFSET_EXCEEDS_LIMIT')

    def test_08_central_jump_and_simultaneous_jumps(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(), self.key)
        feed_pair(mon, central, edge, 1, 1)
        central.advance(100_000_000); edge.advance(100_000_000)
        central.jump_wall(50_000_000)
        edge.jump_wall(50_000_000)
        r1, r2, _, t2 = feed_pair(mon, central, edge, 2, 2)
        self.assertEqual(r1, 'CENTRAL_WALL_STEP_JUMP')
        self.assertEqual(r2, 'EDGE_WALL_STEP_JUMP')
        self.assertFalse(mon.evaluate(t2).ok)

    def test_09_chrony_parser_malformed_nan_inf_and_local_stratum(self):
        for bad in ['', '1,2,3', make_csv(sys_time=float('nan')), make_csv(root_delay=-0.001),
                    make_csv(skew=float('inf')), make_csv(ref_id='ZZZZ'), make_csv(leap='Bogus')]:
            with self.assertRaises(ChronyParseError):
                parse_chronyc_csv(bad)

        tr_local = parse_chronyc_csv(make_csv(ref_id='7F7F0101', ref_ip='', stratum=10))
        self.assertEqual(tr_local.sync_mode, SyncMode.INTERNAL_RELATIVE)
        tr_unsync = parse_chronyc_csv(make_csv(ref_id='00000000', stratum=0, leap='Not synchronised'))
        self.assertEqual(tr_unsync.sync_mode, SyncMode.UNSYNCED)

        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(allow_internal_relative=False), self.key)
        c_local = make_csv(ref_id='7F7F0101', ref_ip='', stratum=10, ref_time=central.wall_ns / 1e9)
        _, _, _, t1 = feed_pair(mon, central, edge, 1, 1, c_csv=c_local)
        self.assertEqual(mon.evaluate(t1).reason, 'EXTERNAL_UTC_REQUIRED')

    def test_10_ntp_source_change_and_unsynced_source(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(), self.key)
        feed_pair(mon, central, edge, 1, 1)
        central.advance(500_000_000); edge.advance(500_000_000)
        e_changed = make_csv(ref_id='0A000005', ref_ip='10.0.0.5', stratum=3, ref_time=edge.wall_ns / 1e9)
        _, r2, _, t2 = feed_pair(mon, central, edge, 2, 2, e_csv=e_changed)
        self.assertEqual(r2, 'EDGE_NTP_SOURCE_CHANGED')
        self.assertFalse(mon.evaluate(t2).ok)

    def test_11_forged_and_stale_clock_health(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(), self.key)
        _, _, _, t1 = feed_pair(mon, central, edge, 1, 1)
        self.assertTrue(mon.evaluate(t1).ok)

        bad_edge = sign_clock_health({
            'role': 'edge', 'robot_id': 'limo-01', 'sender_id': 'attacker', 'boot_id': '101', 'session_id': 'e-s1',
            'seq': 2, 'wall_ns': edge.wall_ns, 'mono_ns': edge.mono_ns, 'boottime_ns': edge.boottime_ns,
            'chrony_csv': make_csv(ref_time=edge.wall_ns / 1e9),
        }, self.other_key)
        self.assertEqual(mon.update_edge_health(bad_edge, edge.mono_ns + 1_000_000), 'EDGE_HEALTH_AUTH_FAILED')

        replay_edge = sign_clock_health({
            'role': 'edge', 'robot_id': 'limo-01', 'sender_id': 'edge_clock', 'boot_id': '101', 'session_id': 'e-s1',
            'seq': 1, 'wall_ns': edge.wall_ns, 'mono_ns': edge.mono_ns, 'boottime_ns': edge.boottime_ns,
            'chrony_csv': make_csv(ref_time=edge.wall_ns / 1e9),
        }, self.key)
        self.assertEqual(mon.update_edge_health(replay_edge, edge.mono_ns + 2_000_000), 'EDGE_STALE_SEQ')

    def test_12_network_asymmetric_delay_bounded_by_rtt_half(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(), self.key)
        _, _, _, t1 = feed_pair(mon, central, edge, 1, 1, rtt_ns=26_000_000, asymmetric_forward_ns=25_000_000)
        self.assertEqual(mon.evaluate(t1).reason, 'CLOCK_OFFSET_EXCEEDS_LIMIT')

    def test_13_suspend_resume_and_boot_id_change(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(), self.key)
        feed_pair(mon, central, edge, 1, 1)
        edge.suspend(5_000_000_000)
        central.advance(100_000_000); edge.advance(100_000_000)
        _, r2, _, t2 = feed_pair(mon, central, edge, 2, 2)
        self.assertEqual(r2, 'EDGE_SUSPEND_RESUME')
        self.assertFalse(mon.evaluate(t2).ok)

        mon.reset_generation()
        feed_pair(mon, central, edge, 3, 1, e_boot='102')
        central.advance(100_000_000); edge.advance(100_000_000)
        _, r2b, _, t3 = feed_pair(mon, central, edge, 4, 1, e_boot='103')
        self.assertEqual(r2b, 'EDGE_BOOT_CHANGED')
        self.assertFalse(mon.evaluate(t3).ok)

    def test_14_edge_health_expiry_cuts_wheel_and_prevents_auto_resume(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(max_health_age_s=1.0), self.key)
        bridge = ClockSafetyBridge(mon, max_monitor_age_s=1.0)

        _, _, _, t1_ns = feed_pair(mon, central, edge, 1, 1, rtt_ns=2_000_000)
        t1_s = t1_ns / 1e9
        bridge.binder.state = 'STANDBY'
        bridge.binder.session_id = 1
        bridge.binder.generation = 1
        bridge.binder.boot_id = 101
        bridge.binder.open_fault_epoch = 1
        bridge.binder.on_heartbeat(t1_s, token=10, generation=1, session_id=1, state=2, reason='ARMED',
                                   boot_id=101, fault_epoch=1, approved=False, approval_epoch=0)
        bridge.step(t1_s, central.wall_ns, edge_boot_id=101, edge_state=2)

        for step_idx in range(2, 5):
            central.advance(400_000_000); edge.advance(400_000_000)
            _, _, _, t2_ns = feed_pair(mon, central, edge, step_idx, step_idx, rtt_ns=2_000_000)
            t2_s = t2_ns / 1e9
            bridge.binder.on_heartbeat(t2_s, token=10 + step_idx, generation=1, session_id=1, state=2, reason='ARMED',
                                       boot_id=101, fault_epoch=1, approved=False, approval_epoch=0)
            dec = bridge.step(t2_s, central.wall_ns, edge_boot_id=101, edge_state=2)
        self.assertTrue(dec.ok)

        bridge.gate.arm_request('op-admin', 'central-p03', t2_s)
        bridge.binder.on_authority(t2_s, True, 'auth-1', 101, 1)
        bridge.step(t2_s, central.wall_ns, edge_boot_id=101, edge_state=2)
        bridge.binder.on_approve_result(t2_s, True, 'OK', 'auth-1')
        bridge.binder.on_heartbeat(t2_s, token=15, generation=1, session_id=1, state=3, reason='OK',
                                   boot_id=101, fault_epoch=1, approved=True, approval_epoch=1)
        bridge.binder.on_twist(t2_s + 0.05, 0.12, 0.1)
        bridge.step(t2_s + 0.05, central.wall_ns + 50_000_000, edge_boot_id=101, edge_state=3)
        self.assertGreater(bridge.wheel_cmd[0], 0.0)

        # 감시 만료(>1.0s) → Mock 바퀴 0 차단, arm 해제, Fence 폐쇄
        central.advance(1_200_000_000); edge.advance(1_200_000_000)
        t_fail_s = (t2_ns + 1_200_000_000) / 1e9
        dec_fail = bridge.step(t_fail_s, central.wall_ns, edge_boot_id=101, edge_state=3)
        self.assertFalse(dec_fail.ok)
        self.assertEqual(bridge.wheel_cmd, (0.0, 0.0))
        self.assertIsNone(bridge.gate.arm)
        self.assertEqual(bridge.fence.block, f'CLOCK_SYNC_FAIL:{dec_fail.reason}')

        # 재동기화 후에도 자동 복구 금지
        central.advance(100_000_000); edge.advance(100_000_000)
        _, _, _, t_rec_ns = feed_pair(mon, central, edge, 5, 5, rtt_ns=2_000_000)
        dec_rec = bridge.step(t_rec_ns / 1e9, central.wall_ns, edge_boot_id=101, edge_state=3)
        self.assertTrue(dec_rec.ok)
        self.assertIsNone(bridge.gate.arm)
        self.assertEqual(bridge.wheel_cmd, (0.0, 0.0))

    def test_15_gazebo_sim_clock_contract_separated(self):
        with self.assertRaises(ValueError):
            SyncMonitor(SyncConfig(sim_time=True), self.key)
        sim = GazeboSimClockContract(max_clock_stall_s=1.0)
        self.assertEqual(sim.is_fresh(1_000_000_000), (False, 'SIM_CLOCK_MISSING'))
        self.assertIsNone(sim.on_clock(100_000_000, 1_000_000_000))
        self.assertEqual(sim.is_fresh(1_500_000_000), (True, 'OK'))
        self.assertEqual(sim.on_clock(90_000_000, 1_600_000_000), 'SIM_CLOCK_REGRESSED')
        self.assertEqual(sim.is_fresh(2_600_000_000), (False, 'SIM_CLOCK_STALLED'))

    def test_16_reconnect_rejects_old_authorization(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(max_health_age_s=1.0), self.key)
        bridge = ClockSafetyBridge(mon, max_monitor_age_s=1.0)

        _, _, _, t1_ns = feed_pair(mon, central, edge, 1, 1)
        t1_s = t1_ns / 1e9
        bridge.binder.state = 'STANDBY'
        bridge.binder.session_id = 1; bridge.binder.generation = 1
        bridge.binder.boot_id = 101; bridge.binder.open_fault_epoch = 1
        bridge.binder.on_heartbeat(t1_s, token=10, generation=1, session_id=1, state=2, reason='ARMED',
                                   boot_id=101, fault_epoch=1, approved=False, approval_epoch=0)
        bridge.step(t1_s, central.wall_ns, edge_boot_id=101, edge_state=2)
        bridge.gate.arm_request('op-admin', 'central-p03', t1_s)
        bridge.binder.on_authority(t1_s, True, 'auth-1', 101, 1)
        bridge.step(t1_s, central.wall_ns, edge_boot_id=101, edge_state=2)
        bridge.binder.on_approve_result(t1_s, True, 'OK', 'auth-1')
        bridge.binder.on_heartbeat(t1_s, token=11, generation=1, session_id=1, state=3, reason='OK',
                                   boot_id=101, fault_epoch=1, approved=True, approval_epoch=1)
        bridge.binder.on_twist(t1_s + 0.05, 0.12, 0.0)
        bridge.step(t1_s + 0.05, central.wall_ns + 50_000_000, edge_boot_id=101, edge_state=3)
        self.assertGreater(bridge.wheel_cmd[0], 0.0)

        central.advance(100_000_000); edge.advance(100_000_000)
        edge.jump_wall(30_000_000)
        feed_pair(mon, central, edge, 2, 2)
        bridge.step((t1_ns + 150_000_000) / 1e9, central.wall_ns, edge_boot_id=101, edge_state=3)
        self.assertEqual(bridge.wheel_cmd, (0.0, 0.0))

        mon.reset_generation()
        bridge.watchdog.reset()
        central.advance(100_000_000); edge.advance(100_000_000)
        _, _, _, t3_ns = feed_pair(mon, central, edge, 3, 3)
        t3_s = t3_ns / 1e9
        bridge.binder.state = 'STANDBY'
        bridge.binder.on_authority(t3_s, True, 'auth-1', 101, 1)
        bridge.binder.on_twist(t3_s, 0.12, 0.0)
        bridge.step(t3_s, central.wall_ns, edge_boot_id=101, edge_state=2)
        self.assertEqual(bridge.wheel_cmd, (0.0, 0.0))

    def test_17_odd_ns_rtt_rounding_and_worst_sensor_age_boundary(self):
        c_wall = 1_795_850_000_000_000_000
        central = VirtualHost(c_wall)
        edge = VirtualHost(c_wall + 19_999_999)
        c_csv = make_csv(ref_id='5BBD5B9D', sys_time=0.0, root_delay=0.0, root_disp=0.0, skew=0.0, resid=0.0, ref_time=c_wall / 1e9)
        e_csv = make_csv(ref_id='64637B7E', sys_time=0.0, root_delay=0.0, root_disp=0.0, skew=0.0, resid=0.0, ref_time=edge.wall_ns / 1e9)
        mon = SyncMonitor(SyncConfig(), self.key)
        # RTT = 1 ns (홀수 나노초) → asymmetry = ceil(1/2) = 1 ns → 19_999_999 + 1 = 20_000_000 PASS
        _, _, _, t1 = feed_pair(mon, central, edge, 1, 1, rtt_ns=1, c_csv=c_csv, e_csv=e_csv)
        dec = mon.evaluate(t1)
        self.assertTrue(dec.ok, dec)
        self.assertEqual(dec.worst_abs_error_ns, 20_000_000)

        # 센서 Age 최악값(e2e_age_worst_ns) 경계 시험: 249ms 나이 + 1ms 불확실성 = 250ms PASS vs +2ms = 251ms STALE
        bridge = ClockSafetyBridge(mon)
        bridge.step(t1 / 1e9, central.wall_ns, 101, 2)
        stamp_ok = (central.wall_ns - (250_000_000 - dec.uncertainty_ns)) + dec.offset_ns
        res_ok = bridge.freshness.evaluate_sample(stamp_ok, t1, t1, central.wall_ns, dec, limit_ns=250_000_000)
        self.assertTrue(res_ok['ok'], res_ok)
        self.assertEqual(res_ok['e2e_age_worst_ns'], 250_000_000)

        stamp_stale = stamp_ok - 1
        res_stale = bridge.freshness.evaluate_sample(stamp_stale, t1, t1, central.wall_ns, dec, limit_ns=250_000_000)
        self.assertFalse(res_stale['ok'])
        self.assertEqual(res_stale['reason'], 'STALE')

    def test_18_edge_source_identity_checked_against_central_ip(self):
        self.assertEqual(ipv4_to_chrony_ref_id('TAILSCALE_IP'), '64637B7E')
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(central_ip='TAILSCALE_IP'), self.key)

        # 정상: Edge RefID == 64637B7E & ref_ip == TAILSCALE_IP
        _, _, _, t1 = feed_pair(mon, central, edge, 1, 1)
        self.assertTrue(mon.evaluate(t1).ok)

        # 다른 RefID로 변조/오동기
        mon2 = SyncMonitor(SyncConfig(central_ip='TAILSCALE_IP'), self.key)
        e_wrong_ref = make_csv(ref_id='5BBD5B9D', ref_ip='91.189.91.157', ref_time=edge.wall_ns / 1e9)
        _, _, _, t2 = feed_pair(mon2, central, edge, 1, 1, e_csv=e_wrong_ref)
        self.assertEqual(mon2.evaluate(t2).reason, 'EDGE_UNEXPECTED_REF_SOURCE')

        # RefID 일치하나 ref_ip 문자열 불일치
        mon3 = SyncMonitor(SyncConfig(central_ip='TAILSCALE_IP'), self.key)
        e_wrong_ip = make_csv(ref_id='64637B7E', ref_ip='10.0.0.99', ref_time=edge.wall_ns / 1e9)
        _, _, _, t3 = feed_pair(mon3, central, edge, 1, 1, e_csv=e_wrong_ip)
        self.assertEqual(mon3.evaluate(t3).reason, 'EDGE_UNEXPECTED_REF_IP')

    def test_19_chronyd_unresponsive_vs_silent_monitor_hang_independent_expiry(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(max_health_age_s=2.0), self.key)
        bridge = ClockSafetyBridge(mon, max_monitor_age_s=0.8)

        _, _, _, t1_ns = feed_pair(mon, central, edge, 1, 1)
        t1_s = t1_ns / 1e9
        bridge.binder.state = 'STANDBY'
        bridge.binder.session_id = 1; bridge.binder.generation = 1
        bridge.binder.boot_id = 101; bridge.binder.open_fault_epoch = 1
        bridge.binder.on_heartbeat(t1_s, token=10, generation=1, session_id=1, state=2, reason='ARMED',
                                   boot_id=101, fault_epoch=1, approved=False, approval_epoch=0)
        bridge.step(t1_s, central.wall_ns, 101, 2)

        for idx in range(2, 5):
            central.advance(400_000_000); edge.advance(400_000_000)
            _, _, _, t_ns = feed_pair(mon, central, edge, idx, idx)
            t_s = t_ns / 1e9
            bridge.binder.on_heartbeat(t_s, token=10 + idx, generation=1, session_id=1, state=2, reason='ARMED',
                                       boot_id=101, fault_epoch=1, approved=False, approval_epoch=0)
            bridge.step(t_s, central.wall_ns, 101, 2)

        bridge.gate.arm_request('op-admin', 'central-p03', t_s)
        bridge.binder.on_authority(t_s, True, 'auth-1', 101, 1)
        bridge.step(t_s, central.wall_ns, 101, 2)
        bridge.binder.on_approve_result(t_s, True, 'OK', 'auth-1')
        bridge.binder.on_heartbeat(t_s + 0.05, token=15, generation=1, session_id=1, state=3, reason='OK',
                                   boot_id=101, fault_epoch=1, approved=True, approval_epoch=1)
        bridge.binder.on_twist(t_s + 0.05, 0.12, 0.0)
        bridge.step(t_s + 0.05, central.wall_ns + 50_000_000, 101, 3)
        self.assertGreater(bridge.wheel_cmd[0], 0.0)

        # (A) chronyd 무응답 구분 확인
        mon.report_central_chrony_error('CHRONYC_EXEC_FAILED:TimeoutExpired', t_ns + 100_000_000)
        self.assertEqual(mon.evaluate(t_ns + 100_000_000).reason, 'CENTRAL_CHRONYD_UNRESPONSIVE')
        mon.central_chrony_error = None  # 복구 가정

        # (B) Central SyncMonitor가 어떠한 종료 알림도 못 보내고 무음 hang/SIGKILL 됨 → step() 미호출
        # 소비 측 tick_consumer()만 0.9s 경과 후 호출해도 IndependentSyncWatchdog가 SYNC_MONITOR_EXPIRED 검출!
        t_hang_s = (t_ns + 900_000_000) / 1e9
        ok, wd_reason = bridge.tick_consumer(t_hang_s, central.wall_ns + 900_000_000, 101, 3)
        self.assertFalse(ok)
        self.assertEqual(wd_reason, 'SYNC_MONITOR_EXPIRED')
        self.assertEqual(bridge.wheel_cmd, (0.0, 0.0))
        self.assertIsNone(bridge.gate.arm)
        self.assertEqual(bridge.fence.block, 'CLOCK_SYNC_FAIL:SYNC_MONITOR_EXPIRED')

    def test_20_cross_robot_and_probe_nonce_replay_rejected(self):
        central = VirtualHost(1_795_850_000_000_000_000)
        edge = VirtualHost(1_795_850_000_000_000_000)
        mon = SyncMonitor(SyncConfig(robot_id='limo-01', central_session_id='cs-1'), self.key)

        # 다른 로봇(limo-02)의 정상 서명 메시지 주입 시도
        other_edge = sign_clock_health({
            'role': 'edge', 'robot_id': 'limo-02', 'sender_id': 'edge_clock', 'boot_id': '101', 'session_id': 'e-s1',
            'seq': 1, 'wall_ns': edge.wall_ns, 'mono_ns': edge.mono_ns, 'boottime_ns': edge.boottime_ns,
            'chrony_csv': make_csv(ref_time=edge.wall_ns / 1e9),
        }, self.key)
        self.assertEqual(mon.update_edge_health(other_edge, edge.mono_ns), 'EDGE_BAD_HEALTH:ROBOT_ID_MISMATCH')

        # Probe nonce 불일치 및 세션 불일치 거부
        req = mon.issue_probe(central.mono_ns, central.wall_ns)
        bad_nonce_rep = sign_clock_health({
            'robot_id': 'limo-01', 'central_session_id': 'cs-1',
            'seq': req['seq'], 'probe_nonce': req['probe_nonce'] ^ 1, 'boot_id': '101',
            't2_e_wall_ns': edge.wall_ns, 't2_e_mono_ns': edge.mono_ns,
            't3_e_wall_ns': edge.wall_ns, 't3_e_mono_ns': edge.mono_ns,
        }, self.key)
        self.assertEqual(mon.on_probe_reply(bad_nonce_rep, central.mono_ns + 1_000_000, central.wall_ns), 'PROBE_NONCE_MISMATCH')

        bad_sess_rep = sign_clock_health({
            'robot_id': 'limo-01', 'central_session_id': 'cs-OLD',
            'seq': req['seq'], 'probe_nonce': req['probe_nonce'], 'boot_id': '101',
            't2_e_wall_ns': edge.wall_ns, 't2_e_mono_ns': edge.mono_ns,
            't3_e_wall_ns': edge.wall_ns, 't3_e_mono_ns': edge.mono_ns,
        }, self.key)
        self.assertEqual(mon.on_probe_reply(bad_sess_rep, central.mono_ns + 1_000_000, central.wall_ns), 'PROBE_SESSION_MISMATCH')

    def test_21_slew_not_double_counted_between_probe_and_chrony(self):
        c_wall = 1_795_850_000_000_000_000
        central = VirtualHost(c_wall)
        # Edge가 아직 15 ms 느림(system_time=+0.015 s) → Probe도 -15 ms, chrony도 +15 ms 관측
        edge = VirtualHost(c_wall - 15_000_000)
        c_csv = make_csv(ref_id='5BBD5B9D', sys_time=0.0, root_delay=0.002, root_disp=0.0005, skew=0.0, resid=0.0, ref_time=c_wall / 1e9)
        e_csv = make_csv(ref_id='64637B7E', sys_time=0.015, root_delay=0.003, root_disp=0.0006, skew=0.0, resid=0.0, ref_time=edge.wall_ns / 1e9)
        mon = SyncMonitor(SyncConfig(edge_syncs_to_central=True), self.key)
        _, _, _, t1 = feed_pair(mon, central, edge, 1, 1, rtt_ns=1_000_000, c_csv=c_csv, e_csv=e_csv)
        dec = mon.evaluate(t1)
        # 이중 합산(15 + 15 = 30 ms)이 아니라 ~15.6 ms로 정확히 판정되어야 함
        self.assertTrue(dec.ok, dec)
        self.assertLess(dec.worst_abs_error_ns, 17_000_000)


if __name__ == '__main__':
    unittest.main(verbosity=2)
