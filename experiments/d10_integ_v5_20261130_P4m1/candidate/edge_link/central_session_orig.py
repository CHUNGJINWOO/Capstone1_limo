"""Central 쪽 세션 상태기계 (ROS 없음, 순수 Python) — 단위 시험이 가능하도록 시간·입출력을 모두 인자로 받는다.

무엇: Central(노트북 역할)이 Edge Command Gate(LIMO 역할)와 맺는 제어 세션을 관리한다.
      Twist(Nav2/Arbiter 출력)를 CmdEnvelope 필드 dict로 바꾸고, 세션 열기→무장→주행 순서를 지킨다.
왜 분리했나: ROS 노드(central_command_adapter.py)는 얇게 두고 판단은 여기에 모아야 장애 시나리오(단절·오래된 토큰·
      이전 세션)를 DDS 없이 결정론적으로 시험할 수 있다. 나중에 claude-01의 Rust limo_link가 이 역할을 대신해도
      "Twist 입력 + 승인 입력 + 상태 JSON 출력"이라는 경계는 그대로이므로 웹/Nav2 쪽 코드는 바뀌지 않는다.
데이터 흐름: on_twist / on_heartbeat / approve / on_open_result → tick(now) → 실행할 action 목록
      (("open_session", sid) | ("send", envelope_dict)). 실제 발행은 호출자가 한다.
안전 원칙(fail-closed):
  * 시작은 항상 HOLD_UNAPPROVED. 운영자가 approve()를 호출해야만 세션을 연다(자동 시작 금지).
  * Edge가 TIMEOUT_STOPPED/FAULT_LATCHED/BOOT_STOPPED이거나, 하트비트가 끊기거나, 세대·세션이 달라지면 즉시 HOLD로 가고
    **다시 approve()가 올 때까지** 아무 명령도 보내지 않는다. 링크가 회복돼도 자동으로 주행을 재개하지 않는다.
  * HOLD 중에는 송신 자체를 멈춘다 → Edge는 스스로 타임아웃 정지한다(Central 정지가 Edge 정지의 전제가 아님).
한계: Central 시계는 판정에 쓰지 않고 로컬 경과 시간(now 인자)만 쓴다. Edge의 실제 수락 여부는 Edge가 결정한다.
"""
from __future__ import annotations

import random
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

# Edge 상태 코드: EdgeHeartbeat.STATE_* 상수(= edge_gate_core.hpp enum State, CP-G03 반영본)와 같아야 한다.
EDGE_STATES = {0: "BOOT_STOPPED", 1: "SESSION_PENDING", 2: "ARMED", 3: "DRIVING", 4: "TIMEOUT_STOPPED", 5: "FAULT_LATCHED"}

HOLD, OPENING, ARMING, APPROVING, ACTIVE = "HOLD_UNAPPROVED", "OPENING", "ARMING", "APPROVING", "ACTIVE"
Action = Tuple[str, Any]


@dataclass
class Config:
    send_hz: float = 20.0          # 명령 송신 주기. Edge 명령 유효기간(250 ms)보다 충분히 짧아야 한다.
    ttl_ms: int = 200              # CmdEnvelope.ttl_ms
    hb_loss_s: float = 0.5         # 하트비트가 이 시간 넘게 없으면 Edge 연결 상실로 본다(Edge 하트비트 20 Hz)
    twist_max_age_s: float = 0.3   # 입력 Twist가 이보다 오래되면 0 속도로 대체(오래된 목표 재사용 금지)
    open_timeout_s: float = 2.0
    arm_timeout_s: float = 1.0
    max_vx: float = 0.15           # Central 쪽 1차 제한. 최종 제한은 Edge 몫이다(이중 방어, Edge보다 느슨하면 안 됨)
    max_wz: float = 0.5
    # 2026-11-26 Edge 계약 갱신(claude-01): 비영 속도는 Edge 쪽 주행 승인(ApproveDrive)이 있어야 수락된다.
    approval_valid_ms: int = 10000  # 승인 1회 유효기간(Edge 상한 max_approval_ms=30 s 이하). 절반이 지나면 새 번호로 갱신
    approve_timeout_s: float = 1.0
    # 승인 출처 ID(ApproveDrive.issuer_id). Edge 파라미터 approval_issuers에 등록된 값이어야 한다(라벨일 뿐 인증 아님 — claude-01 R-8).
    issuer_id: int = 0


@dataclass
class Heartbeat:
    token: int
    generation: int
    session_id: int
    state: int
    reason: str
    rx: float                       # 수신 시 로컬 시각
    boot_id: int = 0                # Edge 프로세스 부팅 식별자(재시작하면 바뀜)
    fault_epoch: int = 0            # 정지 세대: 정지할 때마다 증가하고, 승인은 이 값에 묶인다
    approved: bool = False          # Edge가 지금 유효한 주행 승인을 갖고 있는가
    approval_epoch: int = 0         # Edge가 지금까지 수락한 가장 큰 승인 번호


class CentralSession:
    def __init__(self, cfg: Optional[Config] = None, rng: Optional[random.Random] = None):
        self.cfg = cfg or Config()
        self._rng = rng or random.Random()
        self.state, self.reason = HOLD, "NOT_APPROVED"
        self.session_id = 0
        self.generation = 0
        self.nonce = 0
        self.seq = 0
        self.hb: Optional[Heartbeat] = None
        self.twist: Tuple[float, float, float] = (0.0, 0.0, float("-inf"))  # vx, wz, 수신 시각
        self._entered = 0.0
        self._arm_after_token = 0
        self._next_send = 0.0
        self._open_pending = False
        self._approve_pending = False   # 승인/갱신 요청을 보냈고 응답을 기다리는 중
        self._approval_epoch = 0        # 내가 마지막으로 요청한 승인 번호(단조 증가)
        self._approved_at = 0.0
        self._revoke_pending = False    # HOLD로 갈 때 Edge 승인 철회를 한 번 요청(최선 노력; 끊겼으면 Edge가 스스로 정지)
        self.approved_count = 0
        self.hold_count = 0
        self.sent = 0
        self.sent_nonzero = 0

    # ---- 입력 ----
    def approve(self, now: float) -> str:
        """운영자 재승인. HOLD에서만 의미가 있고, 새 세션 ID를 만들어 OpenSession을 요청하게 한다."""
        if self.state != HOLD:
            return "ALREADY_ACTIVE_OR_OPENING"
        if self.hb is None or now - self.hb.rx > self.cfg.hb_loss_s:
            self.reason = "NO_EDGE_HEARTBEAT"  # Edge가 보이지 않으면 열지 않는다
            return self.reason
        self.approved_count += 1
        self.session_id = self._rng.getrandbits(40) + 10  # 매번 새 난수 — 같은 세션 ID 재사용은 Edge가 거부한다
        self._enter(OPENING, "OPEN_REQUESTED", now)
        self._open_pending = True
        return "OK"

    def revoke(self, now: float, why: str = "OPERATOR_REVOKE") -> None:
        self._hold(why, now)

    def on_heartbeat(self, now: float, token: int, generation: int, session_id: int, state: int, reason: str = "",
                     boot_id: int = 0, fault_epoch: int = 0, approved: bool = False, approval_epoch: int = 0) -> None:
        self.hb = Heartbeat(token, generation, session_id, state, reason, now, boot_id, fault_epoch, approved, approval_epoch)

    def on_approve_result(self, now: float, accepted: bool, reason: str = "") -> None:
        """ApproveDrive 응답. 첫 승인이면 ACTIVE로, 갱신이면 기한만 늘린다. 거부되면 HOLD(재승인은 운영자 몫)."""
        self._approve_pending = False
        if self.state == APPROVING:
            if accepted:
                self._approved_at = now
                self._enter(ACTIVE, "OK", now)
            else:
                self._hold("APPROVE_REJECTED:" + reason, now)
        elif self.state == ACTIVE:
            if accepted:
                self._approved_at = now
            else:
                self._hold("APPROVE_RENEW_REJECTED:" + reason, now)

    def on_twist(self, now: float, vx: float, wz: float) -> None:
        self.twist = (vx, wz, now)

    def on_open_result(self, now: float, accepted: bool, generation: int, nonce: int, reason: str = "") -> None:
        if self.state != OPENING:
            return  # 늦게 도착한 응답은 무시(이미 HOLD로 갔을 수 있다)
        if not accepted:
            self._hold("OPEN_REJECTED:" + reason, now)
            return
        self.generation, self.nonce = generation, nonce
        # Edge 규칙: 세션을 연 **뒤에** 발급된 토큰으로만 무장 가능 → 지금까지 본 토큰보다 큰 토큰을 기다린다.
        self._arm_after_token = self.hb.token if self.hb else 0
        self._enter(ARMING, "WAIT_FRESH_TOKEN", now)

    # ---- 주기 처리 ----
    def tick(self, now: float) -> List[Action]:
        actions: List[Action] = []
        if self.state == HOLD:
            if self._revoke_pending:
                self._revoke_pending = False
                actions.append(("revoke_drive", None))
            return actions
        # 공통 감시: 어느 단계에서든 Edge가 사라지거나 나빠지면 HOLD
        if self.hb is None or now - self.hb.rx > self.cfg.hb_loss_s:
            self._hold("EDGE_HEARTBEAT_LOST", now)
            return actions
        if self.state == OPENING:
            if self._open_pending:
                self._open_pending = False
                actions.append(("open_session", self.session_id))
            elif now - self._entered > self.cfg.open_timeout_s:
                self._hold("OPEN_TIMEOUT", now)
            return actions
        if self.hb.state in (0, 4, 5) and self.state == ACTIVE:
            self._hold("EDGE_" + EDGE_STATES.get(self.hb.state, str(self.hb.state)) + ":" + self.hb.reason, now)
            return actions
        if self.state == ARMING:
            # 세션을 연 직후에는 이전 세션의 TIMEOUT/FAULT 하트비트가 아직 도착할 수 있다(경쟁). 새 세션 ID가 실린
            # 하트비트만 판정에 쓰고, 이전 것은 무시한다. Edge가 새 세션에서 계속 응답하지 않으면 ARM_TIMEOUT이 막는다.
            if self.hb.state in (4, 5) and self.hb.session_id == self.session_id:
                self._hold("EDGE_" + EDGE_STATES[self.hb.state] + ":" + self.hb.reason, now)
            elif self.hb.state in (2, 3) and self.hb.session_id == self.session_id and self.hb.generation == self.generation:
                # 무장 완료 → Edge에 주행 승인을 요청한다. 승인 번호는 Edge가 본 최댓값보다 커야 한다(재사용 금지).
                self._enter(APPROVING, "WAIT_EDGE_APPROVAL", now)
                actions.append(self._approve_action())
                self._next_send = now
            elif now - self._entered > self.cfg.arm_timeout_s:
                self._hold("ARM_TIMEOUT", now)
            elif self.hb.token > self._arm_after_token and now >= self._next_send:
                self._next_send = now + 0.1  # 무장 명령은 0.1 s 간격으로 재시도(토큰 갱신 대기)
                actions.append(("send", self._envelope(0.0, 0.0, nonce=self.nonce)))
            return actions
        if self.state == APPROVING:
            if self.hb.state in (4, 5) and self.hb.session_id == self.session_id:
                self._hold("EDGE_" + EDGE_STATES[self.hb.state] + ":" + self.hb.reason, now)
            elif now - self._entered > self.cfg.approve_timeout_s:
                self._hold("APPROVE_TIMEOUT", now)
            elif now >= self._next_send:      # 승인 대기 중에도 0 속도를 보내 Edge의 ARMED 유휴 타임아웃을 막는다
                self._next_send = now + 1.0 / self.cfg.send_hz
                actions.append(("send", self._envelope(0.0, 0.0)))
            return actions
        # ACTIVE
        if (not self.hb.approved and self.hb.approval_epoch >= self._approval_epoch and not self._approve_pending
                and now - self._approved_at > 0.3):
            self._hold("EDGE_APPROVAL_LOST", now)   # 만료·철회·정지 세대 증가로 Edge 승인이 사라짐(옛 하트비트는 epoch로 걸러냄)
            return actions
        if not self._approve_pending and now - self._approved_at > self.cfg.approval_valid_ms / 2000.0:
            actions.append(self._approve_action())  # 유효기간 절반에서 새 번호로 갱신
        if self.hb.session_id != self.session_id or self.hb.generation != self.generation:
            self._hold("SESSION_OR_GENERATION_MISMATCH", now)
            return actions
        if now >= self._next_send:
            self._next_send = now + 1.0 / self.cfg.send_hz
            vx, wz, t = self.twist
            if now - t > self.cfg.twist_max_age_s:
                vx = wz = 0.0  # 오래된 입력은 0으로 — Nav2가 죽어도 마지막 속도가 반복되지 않는다
            vx = max(-self.cfg.max_vx, min(self.cfg.max_vx, vx))
            wz = max(-self.cfg.max_wz, min(self.cfg.max_wz, wz))
            actions.append(("send", self._envelope(vx, wz)))
        return actions

    # ---- 내부 ----
    def _approve_action(self) -> Action:
        self._approval_epoch = max(self._approval_epoch, self.hb.approval_epoch if self.hb else 0) + 1
        self._approve_pending = True
        return ("approve_drive", {"issuer_id": self.cfg.issuer_id, "boot_id": self.hb.boot_id, "fault_epoch": self.hb.fault_epoch,
                                  "approval_epoch": self._approval_epoch, "valid_ms": self.cfg.approval_valid_ms})

    def _envelope(self, vx: float, wz: float, nonce: int = 0) -> Dict[str, Any]:
        self.seq += 1
        self.sent += 1
        if vx != 0.0 or wz != 0.0:
            self.sent_nonzero += 1
        return {"session_id": self.session_id, "generation": self.generation, "seq": self.seq,
                "echo_token": self.hb.token if self.hb else 0, "nonce": nonce, "ttl_ms": self.cfg.ttl_ms,
                "source": 1, "vx": vx, "wz": wz}

    def _enter(self, st: str, reason: str, now: float) -> None:
        self.state, self.reason, self._entered = st, reason, now
        if st == OPENING:
            self.seq = 0

    def _hold(self, reason: str, now: float) -> None:
        if self.state != HOLD:
            self.hold_count += 1
            self._revoke_pending = self.state in (APPROVING, ACTIVE)
        self._approve_pending = False
        self.state, self.reason, self._entered = HOLD, reason, now

    def snapshot(self, now: float) -> Dict[str, Any]:
        """웹/관제가 읽는 상태. 판정 근거(reason)를 사람이 읽는 문자열로 함께 제공한다."""
        hb = self.hb
        return {"adapter_state": self.state, "reason": self.reason, "session_id": self.session_id, "generation": self.generation,
                "needs_operator_approval": self.state == HOLD, "sent": self.sent, "sent_nonzero": self.sent_nonzero,
                "approved_count": self.approved_count, "hold_count": self.hold_count,
                "edge_state": EDGE_STATES.get(hb.state, "UNKNOWN") if hb else "NO_HEARTBEAT",
                "edge_reason": hb.reason if hb else "", "edge_heartbeat_age_s": round(now - hb.rx, 3) if hb else None,
                "edge_approved": hb.approved if hb else None, "edge_fault_epoch": hb.fault_epoch if hb else None,
                "approval_epoch": self._approval_epoch}
