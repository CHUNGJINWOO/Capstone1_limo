"""D5 Central 명령 결속 상태기계(ROS 없음) — 목표 게이트의 승인(authorization)이 있을 때만 Nav2 속도를 Edge로 보낸다.

출처: fleet_control/dist_sim/central_session.py(claude-02, 사본 central_session_orig.py)를 바탕으로 고쳤다. Edge 계약(OpenSession,
      CmdEnvelope, ApproveDrive, EdgeHeartbeat)은 claude-01의 edge_command_gate 그대로이며 Edge 코드는 바꾸지 않았다.

무엇이 달라졌나(이유)
  1. STANDBY 상태 추가. 원본은 승인을 거두면(revoke) 송신 자체를 멈춘다. Edge 게이트는 명령이 끊기면 2 s 뒤 TIMEOUT_STOPPED,
     다시 2 s 뒤 FAULT_LATCHED(LINK_LOST)가 되고 **LIMO 로컬 reset**을 요구한다. 목표가 하나 끝날 때마다 래치되면 연속 임무·Frontier
     탐색이 불가능하다. 그래서 승인이 없을 때에도 세션은 유지하고 **0 속도만** 20 Hz로 보낸다(0 속도는 승인 없이 받는 Edge 규칙).
     0 속도 유지는 이동 권한이 아니다. 비영 속도에는 여전히 Edge 승인이 필요하다.
  2. 승인은 사람이 누르는 버튼이 아니라 **Central 목표 게이트의 authorization**(활성 목표 + 운영자 arm)에 묶인다. authorization은
     id·Edge boot_id·fault_epoch를 담고, 한 번 끝난 id는 다시 승인에 쓰지 않는다(이전 목표의 자동 재개 금지).
  3. authorization 메시지가 authority_max_age_s(0.3 s)보다 오래되면 없는 것으로 본다(게이트가 죽거나 멈추면 즉시 철회).
  4. 후진(vx<0)·비정상 값은 0으로 바꿔 보낸다. Edge는 범위 밖 명령을 잘라 받지 않고 거부하며, 거부가 이어지면 시간초과 정지가 된다.
     Central에서 미리 정지로 바꾸는 쪽이 더 보수적이다.

상태: HOLD(세션 없음·고장 뒤) → OPENING → ARMING → STANDBY(0 속도) ⇄ APPROVING → ACTIVE(Nav2 속도)
안전 원칙(fail-closed)
  * 시작은 HOLD. operator_open()이 있어야 세션을 연다.
  * Edge 정지(TIMEOUT/LATCHED/BOOT)·하트비트 상실·세션/세대/boot 불일치·Edge fault_epoch 변화 → HOLD. 다시 operator_open()이 필요하다.
  * ACTIVE가 아닌 모든 상태의 속도는 0이다.
한계: Central 시각은 판정에 쓰지 않고 로컬 경과 시간(now, 초·단조)만 쓴다. 실제 수락 여부는 Edge가 결정한다. issuer_id는 라벨이지 인증이 아니다(R-8).
단위: 속도 vx [m/s](base_link 전방), wz [rad/s](반시계 +). 시간 [s].
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

# Edge 상태 코드: EdgeHeartbeat.STATE_* (= edge_gate_core.hpp enum State)와 같아야 한다.
EDGE_STATES = {0: 'BOOT_STOPPED', 1: 'SESSION_PENDING', 2: 'ARMED', 3: 'DRIVING', 4: 'TIMEOUT_STOPPED', 5: 'FAULT_LATCHED'}
EDGE_STOPPED = (0, 4, 5)

HOLD, OPENING, ARMING, STANDBY, APPROVING, ACTIVE = 'HOLD', 'OPENING', 'ARMING', 'STANDBY', 'APPROVING', 'ACTIVE'
Action = Tuple[str, Any]


@dataclass
class Config:
    send_hz: float = 20.0              # 명령 송신 주기. Edge 명령 유효기간 250 ms보다 충분히 짧게.
    ttl_ms: int = 200                  # CmdEnvelope.ttl_ms
    hb_loss_s: float = 0.5             # Edge 하트비트(20 Hz)가 이만큼 없으면 연결 상실
    twist_max_age_s: float = 0.3       # Nav2 속도가 이보다 오래되면 0(오래된 속도 재사용 금지)
    authority_max_age_s: float = 0.3   # 목표 게이트 authorization 유효기간(게이트는 20 Hz로 보낸다)
    open_timeout_s: float = 2.0
    arm_timeout_s: float = 1.0
    max_vx: float = 0.14               # Edge 상한 0.15보다 약간 낮게(부동소수 경계 거부 방지)
    max_wz: float = 0.45               # Edge 상한 0.5보다 약간 낮게
    approval_valid_ms: int = 2000      # Edge 승인 1회 유효기간. 절반에서 갱신. Central이 사라지면 늦어도 이 시간에 승인이 소멸한다.
    approve_timeout_s: float = 1.0
    close_retry_s: float = 0.5         # [V3] close_session 재요청 간격(Edge는 같은 세션의 중복 요청에 멱등 응답)
    close_confirm_s: float = 3.0       # [V3] 이 안에 하트비트로 종료가 확인되지 않으면 송신을 멈추고(기존 시간초과·래치 경로) 신규 승인을 막는다
    issuer_id: int = 0                 # Edge approval_issuers에 등록된 값(라벨)


@dataclass
class Heartbeat:
    token: int
    generation: int
    session_id: int
    state: int
    reason: str
    rx: float
    boot_id: int = 0
    fault_epoch: int = 0
    approved: bool = False
    approval_epoch: int = 0


@dataclass
class Authority:
    authorization_id: str
    boot_id: int
    fault_epoch: int
    rx: float


class CommandBinder:
    def __init__(self, cfg: Optional[Config] = None, rng: Optional[random.Random] = None):
        self.cfg = cfg or Config()
        self._rng = rng or random.SystemRandom()
        self.state, self.reason = HOLD, 'NOT_OPENED'
        self.session_id = self.generation = self.nonce = self.seq = 0
        self.boot_id = 0
        self.open_fault_epoch = None
        self.hb: Optional[Heartbeat] = None
        self.twist: Tuple[float, float, float] = (0.0, 0.0, float('-inf'))
        self.authority: Optional[Authority] = None
        self.active_auth_id: Optional[str] = None
        self.spent_auth: set = set()
        self._entered = 0.0
        self._arm_after_token = 0
        self._next_send = 0.0
        self._open_pending = False
        self._approve_pending = False
        self._approval_epoch = 0
        self._approved_at = 0.0
        self._revoke_pending = False
        self.open_request = ''              # 준비 중·준비된 세션을 연(넘겨받은) 대기 arm 요청 ID
        self._arm_sent = False              # 이 세션에 무장 명령을 보냈는가(보냈으면 Edge가 무장했을 수 있다)
        # [V3] 정상 세션 종료(close_session) 진행 상태. None이 아니면 신규 open·승인을 받지 않는다(FAILSAFE). 새 상태기계가 아니라
        # 기존 STANDBY(0 속도 송신 유지)·HOLD 위에 얹은 정리 기록이다.
        self.closing: Optional[Dict[str, Any]] = None
        self.last_close: Optional[Dict[str, Any]] = None
        self.counters: Dict[str, int] = {}

    def _count(self, k: str) -> None:
        self.counters[k] = self.counters.get(k, 0) + 1

    # ---- 입력 ----
    def operator_open(self, now: float, request_id: str = '') -> str:
        """운영자 arm의 첫 단계: 새 난수 세션을 연다. HOLD에서만. Edge가 보이지 않으면 열지 않는다."""
        if self.closing is not None:
            return 'CLEANUP_PENDING'                    # [V3] 이전 세션 종료가 확인되기 전에는 새 세션을 열지 않는다
        if self.state != HOLD:
            if request_id and self.state in (OPENING, ARMING, STANDBY):
                self.open_request = request_id          # 새 대기 요청이 준비 중인 세션을 넘겨받는다(앞 요청은 회수 권한을 잃는다)
            return 'ALREADY_OPEN'
        if self.hb is None or now - self.hb.rx > self.cfg.hb_loss_s:
            self.reason = 'NO_EDGE_HEARTBEAT'
            return self.reason
        self.session_id = self._rng.getrandbits(40) + 10
        self.open_request, self._arm_sent = request_id, False
        self.authority = None                   # 열기 전에 받은 authorization은 쓰지 않는다
        self._enter(OPENING, 'OPEN_REQUESTED', now)
        self._open_pending = True
        return 'OK'

    def withdraw_open(self, now: float, request_id: str) -> str:
        """대기 arm 요청이 만료·세대 변경·해제됐을 때 **그 요청이 가진** 준비 상태만 되돌린다.

        - 무장 명령을 보내기 전(OPENING, ARMING에서 미송신): HOLD. Edge는 무장 전 세션(SESSION_PENDING)을 pending_timeout(2 s) 뒤 래치
          없이 버린다. 늦게 오는 open 응답은 OPENING이 아니므로 무시된다.
        - 무장 명령을 보낸 뒤·STANDBY: 송신을 멈추면 Edge가 시간초과 정지 → 래치(LIMO 로컬 reset)한다. 그래서 **닫지 않고** 0 속도만 보내는
          상태로 둔다. 이동에는 새 운영자 승인(authorization)이 필요하다.
        - 승인이 쓰는 세션(APPROVING·ACTIVE)은 건드리지 않는다."""
        if not request_id or request_id != self.open_request:
            return 'NOT_OWNER'
        if self.state in (APPROVING, ACTIVE):
            return 'IN_USE'
        self.open_request = ''
        if self.state == HOLD:
            return 'ALREADY_CLOSED'
        if self.state == OPENING or (self.state == ARMING and not self._arm_sent):
            self._open_pending = False
            self._hold('OPEN_WITHDRAWN', now)
            return 'WITHDRAWN'
        return self._start_close(now, request_id)

    def _start_close(self, now: float, request_id: str) -> str:
        """무장 명령을 보낸 세션(ARMING 송신 뒤·STANDBY)의 정상 종료를 시작한다(withdraw_open과 close_for_recovery가 함께 쓴다)."""
        # [V3] 무장 명령을 보낸 세션(ARMING 송신 뒤·STANDBY): Edge에 정상 종료를 요청한다. 확인 전까지 0 속도 송신을 유지해
        # Edge의 무장 유휴 시간초과(2 s → 래치)를 피한다. 승인 경로는 닫는 동안 쓰지 않는다.
        hb = self.hb
        if self.state == ARMING:                       # 무장 응답을 기다리던 중: 0 속도 송신 상태로 바꾸고 세대 감시를 건다
            self.boot_id = hb.boot_id if hb else 0
            self.open_fault_epoch = hb.fault_epoch if hb else None
            self._enter(STANDBY, 'CLOSING_ARMED_SESSION', now)
            self._next_send = now
        self.closing = {'request': request_id, 'session': self.session_id, 'generation': self.generation,
                        'boot': self.boot_id, 'since': now, 'token': hb.token if hb else 0, 'next': now, 'phase': 'CLOSING',
                        'edge_reply': None}
        self.authority = None
        self._count('close_started')
        return 'CLOSING'

    def close_for_recovery(self, now: float, request_id: str) -> str:
        """운영자 복구(R): 열려 있는 세션을 **정상 종료**한다. withdraw_open과 같은 종료 절차를 쓰되 '요청 소유자' 조건이 없다.

        왜 operator_close()를 쓰지 않나: 그 함수는 송신을 그냥 멈춘다. 그러면 Edge가 2 s 뒤 시간초과 정지, 다시 2 s 뒤 래치돼
        LIMO에서 직접 reset해야 한다. 복구는 Edge에 close_session을 보내 승인·세션을 지우고(fault_epoch+1) 래치 없이 닫아야 한다.
        승인이 쓰는 세션(APPROVING·ACTIVE)은 닫지 않는다 — 복구 전제가 '승인 없음'이므로 그 상태면 호출자가 복구를 거부한다.
        반환: ALREADY_CLOSED(세션 없음) · WITHDRAWN(무장 전 세션을 버림) · CLOSING(종료 시작, 확인은 하트비트) · IN_USE · CLEANUP_PENDING."""
        if self.closing is not None:
            return 'CLEANUP_PENDING'
        if self.state in (APPROVING, ACTIVE):
            return 'IN_USE'
        self.open_request = ''
        if self.state == HOLD:
            return 'ALREADY_CLOSED'
        if self.state == OPENING or (self.state == ARMING and not self._arm_sent):
            self._open_pending = False
            self._hold('CLOCK_RECOVER', now)
            return 'WITHDRAWN'
        return self._start_close(now, request_id)

    def on_close_result(self, now: float, accepted: bool, reason: str, request_id: str) -> None:
        """Edge의 close_session 응답. 지금 정리 중인 요청의 응답만 기록한다(늦게 온 다른 요청의 응답은 무시). 응답은 기록일 뿐이고
        종료 확인은 하트비트로만 한다(응답 유실·지연과 무관하게 같은 판단)."""
        c = self.closing
        if c is None or request_id != c['request']:
            self._count('late_close_reply_ignored')
            return
        c['edge_reply'] = (bool(accepted), str(reason)[:40])
        self._count('close_reply_' + ('accepted' if accepted else 'rejected'))

    def _close_evidence(self, now: float) -> Optional[str]:
        """종료 확인 근거(신선한 하트비트, 정리 시작 뒤의 더 새 토큰만). None = 아직 모름."""
        hb, c = self.hb, self.closing
        if hb is None or now - hb.rx > self.cfg.hb_loss_s:
            return None
        if hb.boot_id != c['boot']:
            return 'EDGE_REBOOTED'                     # 그 세션을 가진 Edge 프로세스가 없어졌다
        if hb.token <= c['token']:
            return None
        if hb.state == 0:
            return 'CONFIRMED'                         # BOOT_STOPPED: 활성 세션 없음(정상 종료 또는 세션 대기 만료)
        if hb.state == 5:
            return 'LATCHED'                           # 정지됐지만 래치: 해제는 LIMO 로컬 reset(이 경로로 풀지 않는다)
        return None

    def operator_close(self, now: float, why: str = 'OPERATOR_CLOSE') -> None:
        """송신까지 멈춘다. Edge는 스스로 시간초과 정지→래치(로컬 reset 필요)가 된다. 일반 해제(disarm)는 authority 철회를 쓴다."""
        self._hold(why, now)

    def on_authority(self, now: float, authorize: bool, authorization_id: str = '', boot_id: int = 0,
                     fault_epoch: int = -1) -> None:
        if not authorize or not authorization_id:
            self.authority = None
            return
        self.authority = Authority(authorization_id, boot_id, fault_epoch, now)

    def on_heartbeat(self, now: float, token: int, generation: int, session_id: int, state: int, reason: str = '',
                     boot_id: int = 0, fault_epoch: int = 0, approved: bool = False, approval_epoch: int = 0) -> None:
        self.hb = Heartbeat(token, generation, session_id, state, reason, now, boot_id, fault_epoch, approved, approval_epoch)

    def on_twist(self, created_mono: float, vx: float, wz: float) -> None:
        """created_mono: 속도가 만들어진(local 프로세스가 받은) 단조 시각. 도착 시각이 아니라 생성 시각으로 나이를 잰다."""
        self.twist = (vx, wz, created_mono)

    def on_open_result(self, now: float, accepted: bool, generation: int, nonce: int, reason: str = '') -> None:
        if self.state != OPENING:
            return                              # 늦게 도착한 응답은 무시
        if not accepted:
            self._hold('OPEN_REJECTED:' + reason, now)
            return
        self.generation, self.nonce = generation, nonce
        self._arm_after_token = self.hb.token if self.hb else 0   # 세션을 연 뒤 발급된 토큰으로만 무장
        self._enter(ARMING, 'WAIT_FRESH_TOKEN', now)

    def on_approve_result(self, now: float, accepted: bool, reason: str = '', authorization_id: str = '') -> None:
        self._approve_pending = False
        if self.state not in (APPROVING, ACTIVE) or authorization_id != self.active_auth_id:
            if accepted:
                self._revoke_pending = True     # 이미 끝난 승인 요청이 늦게 수락됨 → 즉시 철회
                self._count('late_approval_revoked')
            return
        if accepted:
            self._approved_at = now
            if self.state == APPROVING:
                self._enter(ACTIVE, 'OK', now)
        else:
            self._end_authorization('APPROVE_REJECTED:' + reason, now)

    # ---- 주기 처리 ----
    def tick(self, now: float) -> List[Action]:
        actions: List[Action] = []
        if self._revoke_pending:
            self._revoke_pending = False
            actions.append(('revoke_drive', None))
        if self.closing is not None:
            c = self.closing
            done = self._close_evidence(now)
            if done:
                self._count('close_' + done.lower())
                self.last_close = {'request': c['request'], 'result': done, 'after_s': round(now - c['since'], 3),
                                   'edge_reply': c['edge_reply']}
                self.closing = None
                if self.state != HOLD:
                    self._hold('SESSION_CLOSED' if done == 'CONFIRMED' else 'EDGE_' + done, now)
                return actions + self._flush_revoke()
            if self.state == HOLD:
                return actions                         # 확인되지 않은 정리: 송신 없음, 신규 open 거부(FAILSAFE)
            if now - c['since'] > self.cfg.close_confirm_s:
                c['phase'] = 'UNCONFIRMED'
                self._count('close_unconfirmed')
                self._hold('CLOSE_UNCONFIRMED', now)   # 송신 중단 → Edge 자체 시간초과·래치(기존 독립 정지)
                return actions + self._flush_revoke()
            if now >= c['next']:
                c['next'] = now + self.cfg.close_retry_s
                actions.append(('close_session', {'boot_id': c['boot'], 'session_id': c['session'],
                                                  'generation': c['generation'], 'request_id': c['request']}))
        if self.state == HOLD:
            return actions
        if self.hb is None or now - self.hb.rx > self.cfg.hb_loss_s:
            self._hold('EDGE_HEARTBEAT_LOST', now)
            return actions + self._flush_revoke()
        if self.state == OPENING:
            if self._open_pending:
                self._open_pending = False
                actions.append(('open_session', self.session_id))
            elif now - self._entered > self.cfg.open_timeout_s:
                self._hold('OPEN_TIMEOUT', now)
            return actions
        if self.state == ARMING:
            mine = self.hb.session_id == self.session_id
            if mine and self.hb.state in (4, 5):
                self._hold('EDGE_%s:%s' % (EDGE_STATES[self.hb.state], self.hb.reason), now)
            elif mine and self.hb.state in (2, 3) and self.hb.generation == self.generation:
                self.boot_id, self.open_fault_epoch = self.hb.boot_id, self.hb.fault_epoch
                self._enter(STANDBY, 'ARMED_ZERO_ONLY', now)
                self._next_send = now
            elif now - self._entered > self.cfg.arm_timeout_s:
                self._hold('ARM_TIMEOUT', now)
            elif self.hb.token > self._arm_after_token and now >= self._next_send:
                self._next_send = now + 0.1
                self._arm_sent = True
                actions.append(('send', self._envelope(0.0, 0.0, nonce=self.nonce)))
            return actions
        # STANDBY / APPROVING / ACTIVE 공통 감시
        why = None
        if self.hb.boot_id != self.boot_id:
            why = 'EDGE_BOOT_CHANGED'
        elif self.hb.state in EDGE_STOPPED:
            why = 'EDGE_%s:%s' % (EDGE_STATES[self.hb.state], self.hb.reason)
        elif self.hb.session_id != self.session_id or self.hb.generation != self.generation:
            why = 'SESSION_OR_GENERATION_MISMATCH'
        elif self.hb.fault_epoch != self.open_fault_epoch:
            why = 'EDGE_FAULT_EPOCH_CHANGED'
        if why:
            self._hold(why, now)
            return actions + self._flush_revoke()
        auth = self._fresh_authority(now)
        if self.state in (APPROVING, ACTIVE):
            if auth is None or auth.authorization_id != self.active_auth_id:
                self._end_authorization('AUTHORITY_ENDED', now)
                actions += self._flush_revoke()
            elif self.state == APPROVING and now - self._entered > self.cfg.approve_timeout_s:
                self._end_authorization('APPROVE_TIMEOUT', now)
                actions += self._flush_revoke()
            elif self.state == ACTIVE:
                if (not self.hb.approved and self.hb.approval_epoch >= self._approval_epoch and not self._approve_pending
                        and now - self._approved_at > 0.3):
                    self._end_authorization('EDGE_APPROVAL_LOST', now)
                    actions += self._flush_revoke()
                elif not self._approve_pending and now - self._approved_at > self.cfg.approval_valid_ms / 2000.0:
                    actions.append(self._approve_action())
        elif self.state == STANDBY and auth is not None and self.closing is None:
            if auth.authorization_id in self.spent_auth:
                self._count('spent_authorization_ignored')
            elif auth.boot_id != self.boot_id or auth.fault_epoch != self.hb.fault_epoch:
                self._count('authority_binding_mismatch')
            else:
                self.active_auth_id = auth.authorization_id
                self._enter(APPROVING, 'WAIT_EDGE_APPROVAL', now)
                actions.append(self._approve_action())
        if now >= self._next_send:
            self._next_send = now + 1.0 / self.cfg.send_hz
            vx = wz = 0.0
            if self.state == ACTIVE and self._fresh_authority(now) is not None:
                vx, wz = self._limited_twist(now)
            actions.append(('send', self._envelope(vx, wz)))
        return actions

    # ---- 내부 ----
    def _fresh_authority(self, now: float) -> Optional[Authority]:
        a = self.authority
        return a if a is not None and now - a.rx <= self.cfg.authority_max_age_s else None

    def _limited_twist(self, now: float) -> Tuple[float, float]:
        vx, wz, t = self.twist
        if now - t > self.cfg.twist_max_age_s:
            return 0.0, 0.0
        if not (math.isfinite(vx) and math.isfinite(wz)):
            self._count('non_finite_zeroed')
            return 0.0, 0.0
        if vx < 0.0:
            self._count('reverse_zeroed')
            vx = 0.0
        return min(self.cfg.max_vx, vx), max(-self.cfg.max_wz, min(self.cfg.max_wz, wz))

    def _approve_action(self) -> Action:
        self._approval_epoch = max(self._approval_epoch, self.hb.approval_epoch) + 1
        self._approve_pending = True
        return ('approve_drive', {'issuer_id': self.cfg.issuer_id, 'boot_id': self.hb.boot_id,
                                  'fault_epoch': self.hb.fault_epoch, 'approval_epoch': self._approval_epoch,
                                  'valid_ms': self.cfg.approval_valid_ms, 'authorization_id': self.active_auth_id})

    def _envelope(self, vx: float, wz: float, nonce: int = 0) -> Dict[str, Any]:
        self.seq += 1
        self._count('sent')
        if vx or wz:
            self._count('sent_nonzero')
        return {'session_id': self.session_id, 'generation': self.generation, 'seq': self.seq,
                'echo_token': self.hb.token if self.hb else 0, 'nonce': nonce, 'ttl_ms': self.cfg.ttl_ms,
                'source': 1, 'vx': vx, 'wz': wz}

    def _end_authorization(self, why: str, now: float) -> None:
        if self.active_auth_id:
            self.spent_auth.add(self.active_auth_id)
        self.active_auth_id = None
        self._approve_pending = False
        self._revoke_pending = True
        self._enter(STANDBY, why, now)
        self._next_send = now                    # 즉시 0 속도를 보낸다

    def _flush_revoke(self) -> List[Action]:
        if self._revoke_pending:
            self._revoke_pending = False
            return [('revoke_drive', None)]
        return []

    def _enter(self, st: str, reason: str, now: float) -> None:
        self.state, self.reason, self._entered = st, reason, now
        if st == OPENING:
            self.seq = 0

    def _hold(self, reason: str, now: float) -> None:
        if self.state != HOLD:
            self._count('hold')
            self._revoke_pending = self.state in (APPROVING, ACTIVE)
        if self.active_auth_id:
            self.spent_auth.add(self.active_auth_id)
        if self.authority:
            self.spent_auth.add(self.authority.authorization_id)
        self.active_auth_id = None
        self.authority = None
        self._approve_pending = False
        self.state, self.reason, self._entered = HOLD, reason, now

    def snapshot(self, now: float) -> Dict[str, Any]:
        hb = self.hb
        c = self.closing
        shown = 'CLOSING' if c is not None and self.state != HOLD else self.state       # [V3] 정리 중은 준비 상태로 보이지 않는다
        return {'binder_state': shown, 'binder_reason': self.reason, 'session_id': self.session_id,
                'cleanup': None if c is None else {'request': c['request'], 'phase': c['phase'], 'age_s': round(now - c['since'], 3),
                                                   'edge_reply': c['edge_reply']},
                'last_close': self.last_close,
                'generation': self.generation, 'active_authorization_id': self.active_auth_id,
                'edge_state': EDGE_STATES.get(hb.state, 'UNKNOWN') if hb else 'NO_HEARTBEAT',
                'edge_reason': hb.reason if hb else '', 'edge_boot_id': str(hb.boot_id) if hb else None,
                'edge_fault_epoch': hb.fault_epoch if hb else None, 'edge_approved': hb.approved if hb else None,
                'edge_heartbeat_age_s': round(now - hb.rx, 3) if hb else None,
                'approval_epoch': self._approval_epoch, 'counters': dict(self.counters)}
