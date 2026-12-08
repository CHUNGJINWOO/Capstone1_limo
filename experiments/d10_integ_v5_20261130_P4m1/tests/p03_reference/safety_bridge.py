# [사본] P0-3 시험용 어댑터(통합 대상 아님). 원본: d5_p03_clock_20261128_G4h1/clock_sync/safety_bridge.py, 경로 두 줄만 변경.
"""SyncMonitor + IndependentSyncWatchdog와 기존 안전 계층(StagingGuard → Fence → GoalGate → CommandBinder → Mock 바퀴) 연결 어댑터.

최종 감사 보강:
  - step()은 SyncMonitor의 상태 하트비트를 IndependentSyncWatchdog로 전달한 뒤,
    tick_consumer(now_mono_s, ...)를 호출해 소비 측을 구동한다.
  - 따라서 Central SyncMonitor 프로세스가 종료되거나 멈춰(hang) step()이 더 이상 상태 하트비트를
    발행하지 못하더라도, 독립 소비 측이 tick_consumer()만으로 SYNC_MONITOR_EXPIRED를 검출하고
    Fence·GoalGate·CommandBinder·Mock 바퀴 출력을 0으로 차단한다.
"""
from __future__ import annotations

import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

CANDIDATE_ROOT = Path(__file__).resolve().parents[2] / 'candidate'   # [통합] 원본의 SECWD 절대 경로 → 이 후보
if str(CANDIDATE_ROOT / 'edge_link') not in sys.path:
    sys.path.insert(0, str(CANDIDATE_ROOT / 'edge_link'))
if str(CANDIDATE_ROOT / 'central') not in sys.path:
    sys.path.insert(0, str(CANDIDATE_ROOT / 'central'))
if str(CANDIDATE_ROOT / 'gate') not in sys.path:
    sys.path.insert(0, str(CANDIDATE_ROOT / 'gate'))

sys.path.insert(0, str(CANDIDATE_ROOT / 'clock_sync'))
from d2_staging_guard import Config as GuardConfig, StagingGuard  # noqa: E402
from central_core import Fence                                    # noqa: E402
from d5_command_binder import CommandBinder, Config as BinderConfig  # noqa: E402
from goal_gate_core import GoalGate, Policy as GatePolicy         # noqa: E402
from sync_monitor import (                                        # noqa: E402
    DataFreshnessEvaluator,
    IndependentSyncWatchdog,
    SyncDecision,
    SyncMode,
    SyncMonitor,
)


def _evidence():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from test_d5_unit import evidence
    return evidence()


class ClockSafetyBridge:
    """P0-3 SyncMonitor · IndependentSyncWatchdog와 기존 D5 안전 체인 통합 브리지."""

    def __init__(self, monitor: SyncMonitor, guard: Optional[StagingGuard] = None,
                 fence: Optional[Fence] = None, gate: Optional[GoalGate] = None,
                 binder: Optional[CommandBinder] = None, max_monitor_age_s: float = 1.0):
        self.monitor = monitor
        self.watchdog = IndependentSyncWatchdog(max_monitor_age_s=max_monitor_age_s)
        self.guard = guard or StagingGuard(GuardConfig(assume_synced=False))
        self.fence = fence or Fence()
        # SP1: 게이트는 안전 증거 없이는 열리지 않는다. 이 시험의 관심사는 시계이므로 나머지 증거는 정상값(mock 프로파일)으로 둔다.
        self.gate = gate or GoalGate(GatePolicy(profile='mock'))
        self.binder = binder or CommandBinder(BinderConfig(issuer_id=77))
        self.freshness = DataFreshnessEvaluator(future_ns=self.guard.cfg.clock_limit_ns)
        self.wheel_cmd: Tuple[float, float] = (0.0, 0.0)
        self.wheel_history: List[Tuple[float, float, float, str]] = []

    def step(self, now_mono_s: float, now_wall_ns: int, edge_boot_id: int, edge_state: int) -> SyncDecision:
        """SyncMonitor가 살아 있을 때 상태 하트비트를 발행하고 소비 측을 구동한다."""
        now_mono_ns = int(round(now_mono_s * 1_000_000_000))
        dec = self.monitor.evaluate(now_mono_ns)
        hb = self.monitor.emit_status_heartbeat(now_mono_ns)
        self.watchdog.on_monitor_status(hb, now_mono_ns)
        self.tick_consumer(now_mono_s, now_wall_ns, edge_boot_id, edge_state, dec_override=dec)
        return dec

    def tick_consumer(self, now_mono_s: float, now_wall_ns: int, edge_boot_id: int,
                      edge_state: int, dec_override: Optional[SyncDecision] = None) -> Tuple[bool, str]:
        """소비 측(안전 계층) 단독 주기: SyncMonitor가 죽거나 멈춰도 독립적으로 만료를 검출한다."""
        now_mono_ns = int(round(now_mono_s * 1_000_000_000))
        wd_ok, wd_reason = self.watchdog.check(now_mono_ns)

        last_st = self.watchdog.last_status or {}
        offset_ns = dec_override.offset_ns if dec_override else last_st.get('offset_ns')
        unc_ns = dec_override.uncertainty_ns if dec_override else last_st.get('uncertainty_ns')
        latched = dec_override.latched_fault if dec_override else last_st.get('latched_fault')
        effective_ok = wd_ok and (dec_override.ok if dec_override else bool(last_st.get('ok')))
        effective_reason = wd_reason if not wd_ok else (dec_override.reason if dec_override else str(last_st.get('reason', 'UNKNOWN')))

        # 1) StagingGuard 시계 근거 갱신
        if effective_ok:
            self.guard.clock_offset_ns = offset_ns
            self.guard.clock_uncertainty_ns = unc_ns
            edge_now_ns = now_wall_ns + (offset_ns or 0)
            self.guard.on_heartbeat(now_mono_s, edge_now_ns, edge_boot_id, edge_state)
        else:
            self.guard.clock_offset_ns = offset_ns
            self.guard.clock_uncertainty_ns = unc_ns
            self.guard.connected = False
            if latched:
                self.guard.block = latched

        # 2) D3 Fence 폐쇄 (원인 코드 보존)
        sess = self.guard.session_json()
        if not effective_ok and self.fence.identity is not None:
            self.fence.stop(f'CLOCK_SYNC_FAIL:{effective_reason}')
        if sess is not None:
            if self.fence.identity is None and sess['connected']:
                self.fence.edge_state(sess)
            elif self.fence.identity is not None and not sess['connected']:
                self.fence.edge_state(sess)

        # 3) GoalGate 갱신 (실패 시 즉시 disarm + 취소, 재동기화 후에도 자동 arm 금지)
        blocks = ['OFFLINE_PROFILE_NO_MOTION']
        if self.fence.block:
            blocks.append(self.fence.block)
        elif not effective_ok:
            blocks.append(effective_reason)
        edge_session = list(self.fence.identity) if self.fence.identity else None
        evidence = _evidence()
        evidence['clock'] = {'ok': effective_ok, 'reason': effective_reason}
        evidence['edge_gate_watch']['edge_boot_id'] = str(edge_boot_id)
        self.gate.update({
            'sim_time': False,
            'central': {
                'age_s': 0.05,
                'blocks': blocks,
                'sensor_fresh': effective_ok and self.fence.block is None,
                'edge_session': edge_session,
                'edge_boot': str(edge_boot_id),
                'session': 'central-p03',
            },
            'edge': {
                'link': effective_ok,
                'age_s': 0.05 if effective_ok else 10.0,
                'writer_fault': {},
                **evidence,
                'binder': self.binder.state,
                'binder_reason': self.binder.reason,
                'boot_id': str(edge_boot_id),
                'fault_epoch': self.binder.open_fault_epoch,
            },
        }, now_mono_s)

        # 4) CommandBinder 권한 철회 및 Mock 바퀴 0 차단
        if not effective_ok or self.gate.arm is None:
            self.binder.on_authority(now_mono_s, False)
            self.binder.on_twist(now_mono_s, 0.0, 0.0)
        actions = self.binder.tick(now_mono_s)
        for kind, arg in actions:
            if kind == 'send':
                vx, wz = float(arg['vx']), float(arg['wz'])
                if not effective_ok or self.gate.arm is None:
                    vx, wz = 0.0, 0.0
                self.wheel_cmd = (vx, wz)
                self.wheel_history.append((now_mono_s, vx, wz, effective_reason))
            elif kind == 'revoke_drive':
                self.wheel_cmd = (0.0, 0.0)
                self.wheel_history.append((now_mono_s, 0.0, 0.0, f'REVOKE:{effective_reason}'))

        if not effective_ok:
            self.wheel_cmd = (0.0, 0.0)
            self.wheel_history.append((now_mono_s, 0.0, 0.0, f'FAIL_CLOSED:{effective_reason}'))
        return effective_ok, effective_reason

    def evaluate_sensor_sample(self, stream: str, sensor_stamp_ns: int, central_rx_mono_ns: int,
                               now_mono_ns: int, central_wall_ns: int, limit_ns: int) -> Dict[str, Any]:
        wd_ok, wd_reason = self.watchdog.check(now_mono_ns)
        if not wd_ok:
            return {
                'ok': False,
                'reason': wd_reason,
                'original_stamp_ns': sensor_stamp_ns,
                'processing_age_ns': max(0, now_mono_ns - central_rx_mono_ns),
                'e2e_age_est_ns': None,
                'e2e_age_worst_ns': None,
            }
        sync = self.monitor.evaluate(now_mono_ns)
        fresh = self.freshness.evaluate_sample(
            sensor_stamp_ns, central_rx_mono_ns, now_mono_ns, central_wall_ns, sync, limit_ns
        )
        if not fresh['ok']:
            return fresh
        now_mono_s = now_mono_ns / 1_000_000_000.0
        guard_rej = self.guard.accept(stream, now_mono_s, sensor_stamp_ns)
        if guard_rej is not None:
            fresh['ok'] = False
            fresh['reason'] = f'GUARD:{guard_rej}'
            return fresh
        fence_rej = self.fence.accept(stream, sensor_stamp_ns, central_wall_ns, limit_ns, self.guard.cfg.clock_limit_ns)
        if fence_rej is not None:
            fresh['ok'] = False
            fresh['reason'] = f'FENCE:{fence_rej}'
            return fresh
        return fresh
