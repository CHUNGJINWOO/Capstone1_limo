"""B안(2026-11-27 후보, **실차 적용 미승인**): Safety Gate 의 래치 전 STALL_PENDING 을 '출력 0 보류'로 처리한다.

배포 Watchdog 은 첫 STALL_PENDING 에서 FAILSAFE 로 간다. 이 모듈은 pending_hold 가 켜졌을 때만 동작한다(기본 꺼짐 = 배포 동작).

보류 중에는 어떤 입력도 전달하지 않고 0 만 낸다. 명령을 '잠깐 더 통과'시키지 않는다.

해제(모두 필요)
  ① 보류 시작 뒤 min_s 이상 0 을 냄
  ② 보류 시작 뒤 받은 Gate 상태가 연속 NORMAL: clear_s 이상, clear_msgs 건 이상, 마지막 것이 신선함
  ③ Watchdog 의 다른 허가 조건에 이상 없음(heartbeat·Agent 제어 루프·Gate 상태 신선도·입력 배타성·모드·Nav2 서버·목표 소유)
     그리고 heartbeat·운용 모드·속도 동기 메시지가 **보류 시작 뒤에 다시 도착**해야 한다(평소의 1.5 s 신선도만으로는 재개하지 않음)
  해제 뒤 settle_s 동안은 입력을 계속 버린다(보류 중 큐에 쌓인 명령). 보류 중 활성 목표가 바뀌었으면 goal_change_settle_s
  (velocity_smoother 가 끝난 목표의 속도를 최대 약 1 s 되풀이하는 것을 넘긴다).

래치(출력 0 고정. Watchdog 은 FAILSAFE 로 가서 trip 1회 → 서버 모드 FAULT)
  PENDING_PERSISTED  0 을 내는데도 PENDING 이 max_pending_s 이상 지속
  HOLD_TIMEOUT       보류가 max_hold_s 안에 해제되지 않음
  REPEATED           window_s 안의 max_in_window 번째 PENDING
  NO_PROGRESS        직전 해제 뒤 progress_min_m 도 못 가고 다시 PENDING 이 no_progress_max 회 연속(첫 번째 포함)
  BUDGET             같은 허가 구간에서 max_total 번 초과
  NO_PROGRESS_AFTER_RESUME  재개한 뒤 0 이 아닌 명령을 progress_deadline_s 동안 전달했는데도 선형 진전이 progress_min_m 에 못 미침
                     (r3 추가: 시뮬에서 PENDING 뒤 Nav2 가 회전 명령만 내면 Gate 가 걸림을 보지 못해 명령이 계속 나갔다.
                      Gate 의 정체 판정은 선속도 명령 0.075 m/s 이상에서만 한다.)
  FAULT_DURING_HOLD  보류 중 다른 고장(Gate 래치·stale·세대 변경·통신 단절·자기 정지 등)
  래치는 조건이 회복돼도 풀리지 않는다. 운영자의 모드 전환으로 래치 때보다 새 revision 의 IDLE 허가를 본 경우, 또는
  Watchdog 재시작에서만 풀린다.

진전 거리는 Gate 가 보고하는 LiDAR 추정 속도(lidar_speed)가 moving_speed 이상인 표본이 **연속 moving_samples 번** 이상일 때만 적분한다.
(r4: 시뮬에서 걸린 채 회전만 할 때 추정 속도 잡음이 0.001~0.05 m/s 로 튀어, 0.025 문턱 하나로는 잡음이 5 cm 로 쌓였다.
 실차의 정지 상태 잡음 크기는 측정하지 않았다 — 현장에서 확인해야 하는 값이다.)
"""
from collections import deque

DEFAULTS = dict(max_pending_s=0.4, min_s=0.3, clear_s=0.3, clear_msgs=3, max_hold_s=2.0, settle_s=0.15, goal_change_settle_s=1.2,
                window_s=30.0, max_in_window=5, progress_min_m=0.05, no_progress_max=3, max_total=40,
                progress_deadline_s=8.0, moving_speed=0.05, moving_samples=3, gate_fresh_s=0.5)


class PendingHold:
    def __init__(self, mono, **params):
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise ValueError(f'unknown pending_hold parameters: {sorted(unknown)}')
        self.p = dict(DEFAULTS, **params)
        for k, v in self.p.items():
            if not v > 0:
                raise ValueError(f'pending_hold parameter {k} must be positive')
        self.mono = mono
        self.active = False
        self.since = self.pending_since = self.clear_since = None
        self.clear_count = 0
        self.goals_at_entry = frozenset()
        self.entry_revision = None          # operator mode revision when the current hold began (a later IDLE may clear its latch)
        self.drop_until = 0.0
        self.latched = None                 # dict(reason, revision, t)
        self.history = deque()
        self.streak = 0                     # consecutive episodes without progress
        self.progress = 0.0
        self.moving_run = 0                 # consecutive Gate samples at or above moving_speed
        self.unproven_s = None              # seconds of non-zero commands forwarded since a resume without proven progress (None = nothing to prove)
        self.last_forward_t = None
        self.total = 0
        self.last_msg_t = None
        self.counters = dict(episodes=0, resumes=0, latches=0, dropped=0)
        self.last_episode = None

    # ------------------------------------------------------------ inputs
    def on_pending(self, goals, revision):
        """A holdable STALL_PENDING status arrived while the Watchdog is authorized. Returns 'HOLD' or ('LATCH', reason)."""
        now = self.mono(); self.last_msg_t = now
        if self.latched:
            return 'HOLD'
        if self.active:                      # same episode: the clear window restarts
            self.clear_since, self.clear_count = None, 0
            if self.pending_since is None:
                self.pending_since = now
            return 'HOLD'
        self.counters['episodes'] += 1; self.total += 1
        while self.history and now - self.history[0] > self.p['window_s']:
            self.history.popleft()
        self.history.append(now)
        self.streak = self.streak + 1 if (self.streak and self.progress < self.p['progress_min_m']) else 1
        self.active, self.since, self.pending_since = True, now, now
        self.clear_since, self.clear_count = None, 0
        self.goals_at_entry = frozenset(goals)
        self.entry_revision = revision
        self.moving_run = 0
        self.last_episode = dict(progress_before_m=round(self.progress, 3), streak=self.streak, in_window=len(self.history))
        self.progress = 0.0
        self.unproven_s = self.last_forward_t = None
        for hit, reason in ((len(self.history) >= self.p['max_in_window'], 'STALL_PENDING_REPEATED'),
                            (self.streak >= self.p['no_progress_max'], 'STALL_PENDING_NO_PROGRESS'),
                            (self.total > self.p['max_total'], 'STALL_PENDING_BUDGET')):
            if hit:
                self.latch(reason, revision)
                return ('LATCH', reason)
        return 'HOLD'

    def on_normal(self, lidar_speed):
        now = self.mono()
        dt = None if self.last_msg_t is None else min(max(now - self.last_msg_t, 0.0), 0.2)
        self.last_msg_t = now
        if self.active:
            self.pending_since = None
            if self.clear_since is None:
                self.clear_since, self.clear_count = now, 0
            self.clear_count += 1
        elif not self.latched:
            moving = (isinstance(lidar_speed, (int, float)) and not isinstance(lidar_speed, bool)
                      and self.p['moving_speed'] <= abs(lidar_speed) < 2.0)
            self.moving_run = self.moving_run + 1 if moving else 0
            if dt and self.moving_run >= self.p['moving_samples']:
                self.progress += abs(lidar_speed) * dt
                if self.progress >= self.p['progress_min_m']:
                    self.unproven_s = None

    def on_fault(self):
        if self.active and not self.latched:
            self.latch('FAULT_DURING_HOLD', self.entry_revision)

    def on_forward(self):
        """A non-zero command is about to be forwarded: after a resume this counts against the progress deadline."""
        if self.unproven_s is None:
            return
        now = self.mono()
        if self.last_forward_t is not None:
            self.unproven_s += min(max(now - self.last_forward_t, 0.0), 0.1)
        self.last_forward_t = now

    def latch(self, reason, revision):
        if self.latched:
            return
        self.counters['latches'] += 1
        self.latched = dict(reason=reason, revision=revision, t=self.mono())
        self.active = False
        self.pending_since = self.clear_since = None

    # ------------------------------------------------------------ control loop
    def tick(self, healthy, goals):
        """Call once per Watchdog cycle while authorized. Returns None, 'RESUME' or ('LATCH', reason)."""
        if self.latched:
            return None
        if not self.active:
            if self.unproven_s is not None and self.unproven_s >= self.p['progress_deadline_s']:
                self.latch('STALL_PENDING_NO_PROGRESS_AFTER_RESUME', self.entry_revision)
                return ('LATCH', 'STALL_PENDING_NO_PROGRESS_AFTER_RESUME')
            return None
        now = self.mono()
        if self.pending_since is not None and now - self.pending_since >= self.p['max_pending_s']:
            self.latch('STALL_PENDING_PERSISTED', self.entry_revision)
            return ('LATCH', 'STALL_PENDING_PERSISTED')
        if now - self.since >= self.p['max_hold_s']:
            self.latch('STALL_PENDING_HOLD_TIMEOUT', self.entry_revision)
            return ('LATCH', 'STALL_PENDING_HOLD_TIMEOUT')
        if (healthy and self.clear_since is not None and now - self.since >= self.p['min_s']
                and now - self.clear_since >= self.p['clear_s'] and self.clear_count >= self.p['clear_msgs']
                and now - self.last_msg_t <= self.p['gate_fresh_s']):
            self.active = False
            self.counters['resumes'] += 1
            changed = frozenset(goals) != self.goals_at_entry
            self.drop_until = now + self.p['goal_change_settle_s' if changed else 'settle_s']
            self.last_episode.update(held_s=round(now - self.since, 3), goal_changed=changed)
            self.unproven_s, self.last_forward_t = 0.0, None
            return 'RESUME'
        return None

    def inhibit(self):
        """Why a command must not be forwarded right now (None = no objection from this module)."""
        if self.latched:
            return 'PENDING_LATCHED'
        if self.active:
            return 'PENDING_HOLD'
        if self.mono() < self.drop_until:
            return 'PENDING_SETTLE'
        return None

    def operator_mode(self, name, revision):
        """The only in-process way out of a latch: a newer operator transition that grants IDLE."""
        if (self.latched and name == 'IDLE' and type(revision) is int
                and (self.latched['revision'] is None or revision > self.latched['revision'])):
            self.latched = None
            self.history.clear(); self.streak = 0; self.total = 0; self.progress = 0.0; self.drop_until = 0.0
            self.unproven_s = self.last_forward_t = None
            return True
        return False

    def status(self):
        now = self.mono()
        return dict(enabled=True, active=self.active, held_s=round(now - self.since, 3) if self.active else None,
                    latched=None if not self.latched else self.latched['reason'], inhibit=self.inhibit(),
                    in_window=sum(1 for t in self.history if now - t <= self.p['window_s']), no_progress_streak=self.streak,
                    progress_m=round(self.progress, 3), unproven_s=None if self.unproven_s is None else round(self.unproven_s, 2), total=self.total, last_episode=self.last_episode, params=self.p, **self.counters)
