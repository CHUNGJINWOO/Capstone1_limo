"""[12-01 후보 S2 'separated' — 미채택, 사용자 승인 전 실차·통합에 쓰지 않는다] 시계 정확도와 네트워크 지연의 판정 분리.

현행('latest')은 프로브 한 번의 왕복이 길면 시계가 맞아도 "20 ms 이내"를 증명하지 못해 막힌다(12-01 학교 Wi-Fi: 통과 0 %).
이 후보는
  - 시계 정확도: chrony 상한 B(= 미적용 slew + 증가한 root delay·dispersion + drift, 기존 _chrony_bound 그대로) <= 20 ms
  - 프로브: 증명이 아니라 **반증**에 쓴다. 프로브 구간 [off - 반왕복, off + 반왕복]이 [-B, +B]와 겹치지 않으면 chrony 주장과
    모순 → 영구 래치(재시작). 왕복이 길수록 반증력이 약하다(반왕복 < 오차 - B인 프로브가 있어야 잡는다).
  - 네트워크 상태(왕복·손실·끊김)는 시계 판정에서 빼고, 기존의 프로브 만료(2 s)·명령 TTL·센서 나이·감독 경로가 담당한다.
20 ms 한도, 인증·세션·재생·점프·suspend·원천 변경·만료 검사는 SyncMonitor 그대로다.
**안전 논거의 차이**: 현행은 chrony와 독립으로 측정해 증명한다. 이 후보는 chrony의 주장을 믿고 모순만 찾는다.
즉 chrony가 틀렸고(알 수 없는 비대칭·오설정) 빠른 프로브가 없는 동안에는 20 ms 초과 오차가 통과할 수 있다.
"""
from __future__ import annotations

from typing import Any, Dict, Optional

from sync_monitor import SyncMonitor


class SeparatedMonitor(SyncMonitor):
    def _bounds(self, now_mono_ns, p, p_age):
        drift = self._compute_drift_budget_ns(max(p_age, 0))
        half = p.asymmetry_bound_ns + drift
        c, e = self.central_sample, self.edge_sample
        hd = self._compute_drift_budget_ns(max(now_mono_ns - c.rx_mono_ns, now_mono_ns - e.rx_mono_ns, 0))
        return p.offset_ns - half, p.offset_ns + half, self._chrony_bound(c, e, hd), drift

    def on_probe_reply(self, reply: Dict[str, Any], now_mono_ns: int, now_wall_ns: int) -> Optional[str]:
        why = super().on_probe_reply(reply, now_mono_ns, now_wall_ns)
        # 평가 주기 사이에 온 프로브도 반증에 쓴다(최신 하나만 보면 놓칠 수 있다).
        if why is None and self.latched_fault is None and self.central_sample is not None and self.edge_sample is not None:
            lo, hi, b, _ = self._bounds(now_mono_ns, self.last_probe, 0)
            if lo > b or hi < -b:
                return self._latch('CLOCK_PROBE_CHRONY_CONTRADICT')
        return why

    def _probe_bound(self, now_mono_ns, p, p_age):
        lo, hi, b, drift = self._bounds(now_mono_ns, p, p_age)
        self.last_bounds = (lo, hi, 1)
        if lo > b or hi < -b:
            self._latch('CLOCK_PROBE_CHRONY_CONTRADICT')
            return None, None, None, drift, 'CLOCK_PROBE_CHRONY_CONTRADICT'
        # 아래 값은 "참 오프셋 ∈ [-B, +B]"를 하류(StagingGuard: |offset| + 불확실도 <= 한도)에 같은 뜻으로 전달한다.
        return 0, b, b, drift, None
