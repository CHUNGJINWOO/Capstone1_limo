"""시계 오차 상한 추정 후보. SyncMonitor의 다른 모든 검사(인증·재생·세션·점프·suspend·chrony 상태·만료·chrony 상한)는 그대로이고
**프로브 상한 계산(_probe_bound)만** 바꾼다. 20 ms 예산(CLOCK_LIMIT_NS)은 바꾸지 않는다.

기호: 참 오프셋 θ = Edge 벽시계 − Central 벽시계. 프로브 i의 t1(C 송신)·t4(C 수신)·t2(E 수신)·t3(E 송신)에서
  θ ≤ t2 − t1 (전달 지연 ≥ 0),  θ ≥ t3 − t4.  즉 θ ∈ [offset_i − RTT_i/2, offset_i + RTT_i/2] (그 교환 시점의 θ).

A 'latest'   : 최신 프로브 하나 + 나이에 비례한 drift. (원본)
B 'rfc8'     : RFC 5905 clock filter 방식(비교용). 최근 8개 중 **왕복이 가장 짧은** 표본의 구간 + 그 나이의 drift. 이전 표본이 현재
               θ에도 유효하다는 가정(그 사이 시계 조정 없음)을 표본별로 확인하지 않는다 → 조정이 있으면 틀릴 수 있다.
C 'interval' : 최근 창의 **모든** 표본 구간을 현재 시점으로 옮겨 교집합을 취한다.
     옮김: θ(now) = θ(i) + Δadj_E − Δadj_C + (raw 시계 상대 drift),  adj = 벽시계 − CLOCK_MONOTONIC_RAW
     (adj의 변화 = 그 호스트 벽시계에 가해진 step·slew의 합. Central 것은 지금 값을, Edge 것은 최신 표본의 값을 쓴다.)
     넓힘: drift(나이) + 측정 잡음 보호폭. 교집합이 비면 가정 중 하나가 깨진 것 → 영구 래치.
     유효 조건: (1) 전달 지연 ≥ 0 (2) 두 호스트 raw 시계의 상대 drift ≤ drift 예산 (3) raw 시계는 불연속이 없다(suspend는 별도 검사)
     (4) 최신 Edge 표본 이후의 Edge 시계 조정은 A와 마찬가지로 알 수 없다(다음 표본까지) (5) 표본 시각이 정직하다(HMAC 인증).
     평균·최솟값 선택이 아니다: 각 구간이 θ를 포함하면 교집합도 반드시 θ를 포함한다.
단위: ns.
"""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Dict, Optional

from sync_monitor import SyncMonitor

WINDOW_S = 4.0               # 표본 최대 유효 기간(보고 주기 0.5 s의 8개). drift 150 ppm × 4 s = 0.6 ms
MAX_SAMPLES = 8
MIN_INITIAL = 4              # 첫 정상 판정에 필요한 표본 수(초기 근거 부족 동안 구동 금지)
ADJ_GUARD_NS = 200_000       # adj(벽−raw) 두 번 읽기의 잡음 보호폭 0.2 ms
ADJ_PAIR_MAX_GAP_NS = 100_000


def read_adj(wall_fn: Callable[[], int] = time.time_ns,
             raw_fn: Callable[[], int] = lambda: time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)) -> Optional[tuple]:
    """(벽시각, raw) 한 쌍. 두 raw 읽기 사이에 벽시각을 읽고, 간격이 크면(선점) 다시 읽는다. 실패하면 None."""
    for _ in range(8):
        a = raw_fn()
        w = wall_fn()
        b = raw_fn()
        if 0 <= b - a <= ADJ_PAIR_MAX_GAP_NS:
            return w, (a + b) // 2
    return None


@dataclass
class Sample:
    seq: int
    t4_mono_ns: int
    offset_ns: int
    half_ns: int             # RTT 상한의 절반(원본 asymmetry_bound)
    adj_e_ns: int = 0
    adj_c_ns: int = 0


class _Windowed(SyncMonitor):
    window_s = WINDOW_S
    max_samples = MAX_SAMPLES

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.samples: deque = deque(maxlen=self.max_samples)
        self.last_bounds = (None, None, 0)

    def reset_generation(self, new_central_session_id: Optional[str] = None) -> None:
        super().reset_generation(new_central_session_id)
        self.samples.clear()

    def _latch(self, reason: str) -> str:
        self.samples.clear()                       # 이상이 확인되면 이전 근거는 모두 버린다
        return super()._latch(reason)

    def on_probe_reply(self, reply: Dict[str, Any], now_mono_ns: int, now_wall_ns: int) -> Optional[str]:
        why = super().on_probe_reply(reply, now_mono_ns, now_wall_ns)
        p = self.last_probe
        if why is None and p is not None and p.seq == reply.get('seq') and self.latched_fault is None:
            if self.samples and p.edge_boot_id != self._boot:
                self.samples.clear()
            self._boot = p.edge_boot_id
            self._store(p, reply, now_mono_ns)
        return why

    _boot: Optional[str] = None

    def _store(self, p, reply, now_mono_ns):
        self.samples.append(Sample(p.seq, p.t4_c_mono_ns, p.offset_ns, p.asymmetry_bound_ns))

    def _fresh(self, now_mono_ns):
        limit = int(self.window_s * 1e9)
        return [s for s in self.samples if 0 <= now_mono_ns - s.t4_mono_ns <= limit]


class RfcFilterMonitor(_Windowed):
    """B: RFC 5905 §10의 선택 규칙만 가져온 비교 후보(popcorn 억제·가중 dispersion은 넣지 않음)."""

    def _probe_bound(self, now_mono_ns, p, p_age):
        fresh = self._fresh(now_mono_ns)
        if not fresh:
            return None, None, None, 0, 'CLOCK_NO_FRESH_SAMPLE'
        best = min(fresh, key=lambda s: s.half_ns)
        drift = self._compute_drift_budget_ns(now_mono_ns - best.t4_mono_ns)
        unc = best.half_ns + drift
        self.last_bounds = (best.offset_ns - unc, best.offset_ns + unc, len(fresh))
        return best.offset_ns, unc, abs(best.offset_ns) + unc, drift, None


class IntervalMonitor(_Windowed):
    """C: 조정량 추적 + 구간 교집합 + 모순 래치."""

    def __init__(self, *a, central_adj_fn: Optional[Callable[[], Optional[int]]] = None, min_initial: int = MIN_INITIAL, **k):
        super().__init__(*a, **k)
        self.central_adj_fn = central_adj_fn or self._live_adj
        self._issue_adj = {}                       # [12-01, Claude-06 검토] 프로브 발행 때의 Central adj
        self.min_initial = min_initial
        self.established = False

    @staticmethod
    def _live_adj() -> Optional[int]:
        pair = read_adj()
        return None if pair is None else pair[0] - pair[1]

    def reset_generation(self, new_central_session_id: Optional[str] = None) -> None:
        super().reset_generation(new_central_session_id)
        self.established = False
        self._issue_adj = {}

    def note_issue(self, seq: int) -> None:
        self._issue_adj[seq] = self.central_adj_fn()
        while len(self._issue_adj) > 64:
            self._issue_adj.pop(min(self._issue_adj))

    def issue_probe(self, now_mono_ns: int, now_wall_ns: int):
        req = super().issue_probe(now_mono_ns, now_wall_ns)
        self.note_issue(req['seq'])
        return req

    def _store(self, p, reply, now_mono_ns):
        v = [reply.get(k) for k in ('t2_e_raw_ns', 't3_e_raw_ns')]
        adj_c = self.central_adj_fn()
        if any(type(x) is not int for x in v) or adj_c is None:
            self._inc('probe_without_raw')                 # raw 시각이 없으면 C의 근거로 쓰지 않는다(fail-closed)
            return
        adj2, adj3 = p.t2_e_wall_ns - v[0], p.t3_e_wall_ns - v[1]
        if abs(adj3 - adj2) > ADJ_GUARD_NS:
            self._inc('probe_adjusted_during_exchange')    # 교환 중 Edge 시계가 조정됨: 이 표본의 구간식이 성립하지 않는다
            return
        sent = self._issue_adj.pop(p.seq, None)
        if sent is None:
            # [12-01 재검토] 발행 때 값이 없으면(읽기 실패·note_issue 누락) 교환 중 조정이 없었음을 증명할 수 없다 → 닫는 쪽
            self._inc('probe_without_central_issue_adj')
            return
        if abs(adj_c - sent) > ADJ_GUARD_NS:
            self._inc('probe_adjusted_during_exchange_central')   # 교환 중 Central 시계가 조정됨
            return
        self.samples.append(Sample(p.seq, p.t4_c_mono_ns, p.offset_ns, p.asymmetry_bound_ns, adj3, adj_c))

    def _probe_bound(self, now_mono_ns, p, p_age):
        fresh = self._fresh(now_mono_ns)
        if not fresh or fresh[-1].seq != p.seq:
            return None, None, None, 0, 'CLOCK_NO_FRESH_SAMPLE'     # 최신 프로브가 근거로 못 쓰이면 과거 표본으로 대신하지 않는다
        if not self.established and len(fresh) < self.min_initial:
            return None, None, None, 0, 'CLOCK_EVIDENCE_INSUFFICIENT'
        adj_c_now = self.central_adj_fn()
        if adj_c_now is None:
            return None, None, None, 0, 'CLOCK_ADJ_UNREADABLE'
        latest = fresh[-1]
        lo, hi, drift_latest = None, None, 0
        for s in fresh:
            shift = (latest.adj_e_ns - s.adj_e_ns) - (adj_c_now - s.adj_c_ns)
            drift = self._compute_drift_budget_ns(now_mono_ns - s.t4_mono_ns)
            half = s.half_ns + drift + ADJ_GUARD_NS
            a, b = s.offset_ns + shift - half, s.offset_ns + shift + half
            lo = a if lo is None else max(lo, a)
            hi = b if hi is None else min(hi, b)
            if s is latest:
                drift_latest = drift
        if lo > hi:
            self._latch('CLOCK_PROBE_INTERVALS_CONTRADICT')
            return None, None, None, drift_latest, 'CLOCK_PROBE_INTERVALS_CONTRADICT'
        self.last_bounds = (lo, hi, len(fresh))
        offset = (lo + hi) // 2
        unc = max(hi - offset, offset - lo)
        worst = max(abs(lo), abs(hi))
        if worst <= self.cfg.clock_limit_ns:
            self.established = True
        return offset, unc, worst, drift_latest, None


class ShortIntervalMonitor(IntervalMonitor):
    """C2: 창을 만료 한도(2.0 s)와 같게 줄인 C. 과거 근거의 나이가 A가 이미 허용하는 나이를 넘지 않는다.
    가정이 깨졌을 때 과거 표본이 장애를 가릴 수 있는 최장 시간도 2 s로 묶인다(대신 지터에서 가용성이 줄 수 있다)."""
    window_s = 2.0
    max_samples = 4

    def __init__(self, *a, **k):
        k.setdefault('min_initial', 3)
        super().__init__(*a, **k)


class IntervalDriftMonitor(IntervalMonitor):
    """[12-01 사용자 승인: 개발·격리 검증만] 감사 보고의 'interval_drift'(창 15 s, 프로브 최대 30개).

    감사 식(구간에 drift만 더해 교집합)과 달리, 기존 IntervalMonitor처럼 **벽시계-raw 변화(chrony slew·step)** 를 구간에 옮겨 적용한다.
    주행 판정에는 쓰지 않는다(그림자 계산 전용). 알려진 위험: 창이 길어, 점프 검사(10 ms)보다 작은 raw 밖 오차가 쌓이면 오래된 빠른
    표본이 새 느린 표본의 모순을 가릴 수 있다(최장 창 길이).
    """
    window_s = 15.0
    max_samples = 30


MONITORS = {'latest': SyncMonitor, 'rfc8': RfcFilterMonitor, 'interval': IntervalMonitor, 'interval2': ShortIntervalMonitor,
            'interval_drift': IntervalDriftMonitor}
