"""경량 최종 안전 판단(ROS 비의존). `/cmd_vel` 직전의 단일 관문이 내보낼 속도를 정한다. [후보 v0, 2026-12-02, 미검증 실차]

학습 메모 — 기존 대형 Safety Gate(약 1,900줄)에서 '꼭 필요한 책임'만 남겼다(감사 §4.3).
  1. 닫힌 상태에서 시작: 필수 입력이 모두 건강하게 한동안 들어오고, 그때 명령이 0이어야 NORMAL.
  2. 비정상값(NaN/Inf), 속도 한도 초과, 센서·명령 끊김, 비상정지, 걸림(STALL), 다른 발행자 → 0.
     (명령 끊김은 래치 없이 0: Nav2가 쉬는 정상 상황. 나머지는 래치)
  3. 래치는 사람의 reset으로만 풀린다. 원인이 사라지고 입력 명령이 0일 때만 받는다.
     reset 뒤에도 '0 명령(또는 침묵)'을 한 번 본 뒤에야 새 명령을 통과시킨다 → 해제만으로 재출발하지 않는다.
  4. 오래된 명령은 다시 내보내지 않는다. 후진은 0으로 만든다(기존 정책 유지).
시간은 호출자가 넘기는 단조 시계(초). 측정 stamp의 나이는 호출자가 계산해 넘긴다(같은 컴퓨터 시계).
"""
import math
from collections import deque

from stall_motion import LOW_FORWARD_INFO, MotionJudge

UNCERTAIN_HOLD_S = 0.5      # 전진 중 '판정 불확실'이 이만큼 이어지면 정지(사용자 결정 12-02: 안전에 영향을 주는 불확실은 정지)

MAX_FUTURE_STAMP_S = 0.2    # 같은 컴퓨터 시계: 측정 stamp가 이보다 더 미래면 신선한 입력이 아니다(기존 1.0 s에서 좁힘)
AUTHORITY_TIMEOUT_S = 1.0   # 웹 Agent의 임무 권한 신호(10 Hz)가 이만큼 끊기면 '예상치 못한 상실'
ORIGIN_TIMEOUT_S = 0.5      # 명령의 출처(controller/behavior 출력)가 이 안에 있어야 비영 출력. controller 20 Hz, behavior 10 Hz
LOOP_STALL_S = 0.5          # 판정 주기(20 ms)가 이보다 벌어지면 이 노드가 멈췄던 것 → 래치
BASE_GUARD_TIMEOUT_S = 3.0  # 하위 드라이버의 guarded_motion=true 확인(1 Hz)이 유효한 시간

# [d33 후보, 2026-12-04 사용자 승인 시험] 제한 후진. 뒤를 보는 센서가 없으므로 '방금 앞으로 지나온 자리'로만 짧게 되돌아간다.
# 지나온 뒤에 들어온 사람·물체는 알 수 없다. 기본은 꺼짐(allow_backoff=False)이며, 요청(/safety/backoff)이 있을 때 한 번만 동작한다.
BACKOFF_SPEED = 0.05        # m/s (고정값. 설정으로 키울 수 없다)
BACKOFF_DIST = 0.15         # m, 한 번의 최대 거리
BACKOFF_TIME = 3.5          # s, odom 이 틀려도 넘지 못하는 시간 상한
BACKOFF_COOLDOWN = 20.0     # s
BACKOFF_MAX_COUNT = 5       # 노드 수명 동안의 최대 횟수
BACKOFF_FORWARD_AGAIN = 0.30  # m, 다음 후진 전에 다시 앞으로 간 거리
BACKOFF_TOTAL_DIST = 0.45   # m, 노드 수명 동안 후진 거리의 합(해제 reset 으로 되돌아가지 않는다)
BACKOFF_MIN_DIST = 0.05     # m, 남은 한도가 이보다 작으면 거절
BACKOFF_SETTLE = 1.0        # s, 후진이 끝난 뒤 무조건 0. 이 시간 안에 받은 명령은 버린다
TRAIL_STEP = 0.02
TRAIL_AGE = 90.0
TRAIL_NEAR = 0.06           # 되돌아갈 지점이 지나온 점에서 이 안에 있어야 한다

INIT, NORMAL, LATCHED = 'INIT', 'NORMAL', 'LATCHED'
ZERO = (0.0, 0.0)


def finite(*values):
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values)


class Limits:
    """문턱은 기존 구성에서 가장 좁은 값을 쓴다(완화 없음). 실차 실측으로 확정한 값이 아니다."""

    def __init__(self, max_vx=0.15, max_wz=0.5, cmd_timeout=0.25, sensor_timeout=0.38, max_stamp_age=1.0,
                 arm_hold=0.5, stall_window=1.5, required=('scan', 'odom', 'depth', 'motion'), estop_hold=1.0, stall_latch=True, min_icp_inliers=100.0,
                 require_authority=True, require_base_guard=False, uncertain_latch=True, stall_judge_latch=True, allow_backoff=False):
        vals = (max_vx, max_wz, cmd_timeout, sensor_timeout, max_stamp_age, arm_hold, stall_window)
        # 설정값이 NaN이면 모든 비교가 거짓이 되어 검사가 사라진다(감사 E1). 시작을 거부한다.
        if not finite(*vals) or min(vals) <= 0 or max_vx > 0.3 or max_wz > 1.0 or cmd_timeout > 0.5 or sensor_timeout > 0.5 or max_stamp_age > 2.0:
            raise ValueError('안전 설정값이 허용 범위를 벗어남: %r' % (vals,))
        required = tuple(required)
        if not required or not set(required) <= {'scan', 'odom', 'depth', 'motion'} or 'scan' not in required or 'odom' not in required:
            raise ValueError('필수 입력에는 scan·odom이 반드시 있어야 함: %r' % (required,))
        self.max_vx, self.max_wz, self.cmd_timeout, self.sensor_timeout = max_vx, max_wz, cmd_timeout, sensor_timeout
        self.max_stamp_age, self.arm_hold, self.stall_window, self.required = max_stamp_age, arm_hold, stall_window, required
        if not finite(estop_hold) or not 0.2 <= estop_hold <= 10:
            raise ValueError('estop_hold는 0.2~10 s')
        self.estop_hold = estop_hold
        if type(stall_latch) is not bool:
            raise ValueError('stall_latch는 true/false')
        self.stall_latch = stall_latch              # false: 모터 출력이 잠긴 무구동 시험에서만(표시만)
        if not finite(min_icp_inliers) or min_icp_inliers < 100.0:
            raise ValueError('min_icp_inliers는 100 이상(기존 Gate 값, 완화 금지)')
        self.min_icp_inliers = float(min_icp_inliers)
        if type(require_authority) is not bool or type(require_base_guard) is not bool:
            raise ValueError('require_authority·require_base_guard는 true/false')
        self.require_authority, self.require_base_guard = require_authority, require_base_guard
        # [12-02 사용자 승인 B] false면 'stall_uncertain'(LiDAR로 이동을 확인할 수 없음)은 래치하지 않고 stall_suspect 표시만 한다.
        # 실제 걸림('stall': 이동이 관측되는데 안 움직임)·센서 끊김·비상정지·명령 만료·권한 상실은 이 값과 무관하게 그대로 래치한다.
        if type(uncertain_latch) is not bool:
            raise ValueError('uncertain_latch는 true/false')
        self.uncertain_latch = uncertain_latch
        # [12-02 현장 사용자 승인] false면 'stall'(이동이 관측되는데 명령만큼 안 움직임)도 래치하지 않고 stall_suspect 표시만 한다.
        # 점자블럭(바닥 돌기)에서 바퀴가 헛돌아 이동 추정이 명령을 못 따라가는 오탐 때문이다. 진짜로 막혔을 때도 바퀴가 계속 돈다는 위험이 있다.
        # 센서 끊김·비상정지·명령 만료·권한 상실·충돌 감시 정지 등 나머지 래치는 이 값과 무관하게 그대로다.
        if type(stall_judge_latch) is not bool:
            raise ValueError('stall_judge_latch는 true/false')
        self.stall_judge_latch = stall_judge_latch
        if type(allow_backoff) is not bool:
            raise ValueError('allow_backoff는 true/false')
        self.allow_backoff = allow_backoff


class SafetyCore:
    def __init__(self, limits: Limits):
        self.lim = limits
        self.state = INIT
        self.reasons = []
        self.sensors = {}                    # 이름 -> (수신 시각, stamp)
        self.cmd = None                      # (수신 시각, vx, wz)
        self.estop_at = None                 # 마지막 비상정지 true를 받은 시각
        self.quality = None                  # (수신 시각, ICP 대응점 수)
        self.observed = None                 # (수신 시각, 전방 관측 정보 비율 또는 None)
        self.unclear_since = None
        self.foreign = False
        self.stall_suspect = False
        self.healthy_since = None
        self.need_zero = True                # 시작·해제 뒤: 0 명령이나 cmd_timeout 이상의 침묵을 본 다음에만 통과
        self.quiet_ref = None                # 침묵을 재는 기준 시각(마지막 명령·해제·시작)
        self.judge = MotionJudge(displacement_window=limits.stall_window)
        self.auth = None                     # (수신 시각, 허용 여부) — 웹 Agent의 임무 권한
        self.origin_at = None                # 명령 출처 토픽을 마지막으로 받은 시각
        self.base_at = None                  # 하위 드라이버 보호 모드를 마지막으로 확인한 시각
        self.last_step = None
        self.pose = None                     # (수신 시각, x, y, yaw) — 휠 odom
        self.trail = deque()                 # 앞으로 지나온 점 (시각, x, y)
        self.forward_since = 0.0             # 직전 후진 뒤 앞으로 간 거리
        self.backoff = None                  # 진행 중인 후진 (시작 시각, x, y, yaw)
        self.backoff_end = None              # 마지막 후진이 끝난 시각
        self.backoff_count = 0
        self.backoff_result = ''
        self.backoff_target = 0.0
        self.backoff_total = 0.0             # 한도에서 깎은 거리(odom 과 '명령 시간×속도' 중 큰 값)
        self.backoff_report = None           # 마지막 후진의 계측 기록(dict)
        self.settle_until = None

    # ---- 제한 후진
    def odom_pose(self, now, x, y, yaw):
        if not finite(now, x, y, yaw):
            self.pose = None
            self.trail.clear()
            self._end_backoff(now, 'ODOM_INVALID')
            return
        prev, self.pose = self.pose, (now, float(x), float(y), float(yaw))
        if prev is None:
            return
        dx, dy = x - prev[1], y - prev[2]
        step = math.hypot(dx, dy)
        if step > 0.2:                       # odom 원점이 바뀌었거나 튐: 지나온 기록을 믿지 않는다
            self.trail.clear()
            self.forward_since = 0.0
            self._end_backoff(now, 'ODOM_JUMP')
            return
        along = dx * math.cos(yaw) + dy * math.sin(yaw)
        if along > 0 and self.backoff is None:
            self.forward_since += along
            r = self.backoff_report
            if r is not None and r['forward_again_s'] is None and self.forward_since >= BACKOFF_FORWARD_AGAIN:
                # '정체 해소'의 odom 근거: 후진 뒤 다시 앞으로 0.30 m 를 갔다(장애물을 피해 갔는지는 말하지 않는다)
                self.backoff_report = dict(r, forward_again_s=round(now - self.backoff_end, 2))
            if not self.trail:
                self.trail.append((prev[0], prev[1], prev[2]))
            last = self.trail[-1]
            if math.hypot(x - last[1], y - last[2]) >= TRAIL_STEP:
                self.trail.append((now, float(x), float(y)))
        while self.trail and now - self.trail[0][0] > TRAIL_AGE:
            self.trail.popleft()

    def request_backoff(self, now):
        """(수락 여부, 사유). 수락해도 매 주기의 고장·권한 검사를 그대로 거친다."""
        if not self.lim.allow_backoff:
            return False, 'BACKOFF_DISABLED'
        if not finite(now) or self.state != NORMAL:
            return False, 'NOT_NORMAL'
        if self.faults(now):
            return False, 'FAULT_PRESENT'
        if self.lim.require_authority and not self.authority_ok(now):
            return False, 'NO_AUTHORITY'
        if self.backoff is not None:
            return False, 'ALREADY_ACTIVE'
        if self.cmd is not None and 0 <= now - self.cmd[0] <= self.lim.cmd_timeout and (abs(self.cmd[1]) > 1e-3 or abs(self.cmd[2]) > 1e-3):
            return False, 'MOTION_COMMAND_PRESENT'
        if self.backoff_count >= BACKOFF_MAX_COUNT:
            return False, 'COUNT_LIMIT'
        if self.backoff_end is not None and now - self.backoff_end < BACKOFF_COOLDOWN:
            return False, 'COOLDOWN'
        if self.backoff_end is not None and self.forward_since < BACKOFF_FORWARD_AGAIN:
            return False, 'NO_FORWARD_SINCE_LAST'
        if self.pose is None or not 0 <= now - self.pose[0] <= self.lim.sensor_timeout:
            return False, 'ODOM_STALE'
        target = min(BACKOFF_DIST, BACKOFF_TOTAL_DIST - self.backoff_total)
        if target < BACKOFF_MIN_DIST - 1e-9:
            return False, 'DISTANCE_BUDGET'
        _, x, y, yaw = self.pose
        recent = [(px, py) for t, px, py in self.trail if now - t <= TRAIL_AGE]
        for d in (0.05, min(0.10, target), target):
            bx, by = x - d * math.cos(yaw), y - d * math.sin(yaw)
            if not any(math.hypot(bx - px, by - py) <= TRAIL_NEAR for px, py in recent):
                return False, 'BEHIND_NOT_TRAVERSED'
        self.backoff = (now, x, y, yaw)
        self.backoff_target = target
        self.backoff_count += 1
        self.backoff_result = 'ACTIVE'
        self.cmd = None
        return True, 'ACCEPTED'

    def _end_backoff(self, now, why):
        if self.backoff is None:
            return
        t0, x0, y0, yaw0 = self.backoff
        self.backoff = None
        self.backoff_end, self.backoff_result, self.forward_since = now, why, 0.0
        elapsed = max(0.0, now - t0)
        moved = side = turned = end = None
        if self.pose is not None:
            _, x, y, yaw = self.pose
            moved = -((x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0))
            side = abs(-(x - x0) * math.sin(yaw0) + (y - y0) * math.cos(yaw0))
            turned = abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
            end = [round(x, 4), round(y, 4), round(yaw, 4)]
        commanded = min(elapsed * BACKOFF_SPEED, self.backoff_target)
        charged = max(commanded, moved or 0.0)           # odom 이 덜 재도 한도는 명령한 만큼 깎는다
        self.backoff_total += charged
        rnd = lambda v: None if v is None else round(v, 4)
        self.backoff_report = {'seq': self.backoff_count, 'result': why, 'target_m': rnd(self.backoff_target), 'duration_s': rnd(elapsed),
                               'commanded_m': rnd(commanded), 'odom_m': rnd(moved), 'odom_side_m': rnd(side), 'odom_turn_rad': rnd(turned),
                               'start': [round(x0, 4), round(y0, 4), round(yaw0, 4)], 'end': end,
                               'total_m': rnd(self.backoff_total), 'forward_again_s': None}
        self.trail.clear()
        # 후진 전에 쌓였거나 후진 중에 온 명령은 버리고, 잠깐 0 을 유지한 뒤 새로 오는 명령만 본다.
        # (계속 보내는 조종기에게 0 명령까지 요구하면 후진 뒤에 영영 다시 움직이지 못한다 → 시간으로 끊는다)
        self.cmd, self.quiet_ref, self.settle_until = None, now, now + BACKOFF_SETTLE
        self.judge.reset()
        self.unclear_since = None
        self.stall_suspect = False

    # ---- 입력
    def latch(self, reason):
        self._end_backoff(self.last_step or 0.0, 'LATCHED')
        if self.state != LATCHED:
            self.state, self.reasons = LATCHED, [reason]
        elif reason not in self.reasons:
            self.reasons.append(reason)
        self.cmd = None                      # 래치 전에 받은 명령은 버린다

    def sensor(self, name, now, stamp, stamp_age, ok=True):
        """ok=False는 내용이 비정상(NaN 등)이라는 뜻: 래치하고 신선도에 넣지 않는다."""
        if not ok or not finite(now, stamp, stamp_age):
            self.latch(f'{name}:INVALID_DATA')
            self.sensors.pop(name, None)
            return
        if name == 'motion' and not self.quality_ok(now):
            return                           # 품질을 확인하지 못한 이동 추정은 신선한 입력으로 세지 않는다 → 끊김 판정
        if stamp_age > self.lim.max_stamp_age or stamp_age < -MAX_FUTURE_STAMP_S:
            return                           # 오래되었거나 미래의 측정: 신선한 입력으로 세지 않는다 → 끊김 판정으로 이어짐
        prev = self.sensors.get(name)
        if prev is not None and stamp <= prev[1]:
            return                           # stamp가 나아가지 않는 반복 메시지는 세지 않는다
        self.sensors[name] = (now, stamp)

    def motion_quality(self, now, inliers):
        """ICP 진단(대응점 수). 비정상값은 래치, 부족하면 그 동안의 이동 근거를 인정하지 않는다(기존 Gate의 ICP 저하 차단 유지)."""
        if not finite(now, inliers):
            self.latch('motion:INVALID_DATA')
            self.quality = None
            return
        self.quality = (now, float(inliers))

    def quality_ok(self, now):
        q = self.quality
        return q is not None and 0 <= now - q[0] <= self.lim.sensor_timeout and q[1] >= self.lim.min_icp_inliers

    def observability(self, now, forward_info):
        """스캔의 전방 관측 정보(stall_motion.forward_information). 평행 벽처럼 앞뒤 이동이 안 보이면 작아지고, 판단 불가면 None."""
        if not finite(now) or (forward_info is not None and not finite(forward_info)):
            self.observed = None
            return
        self.observed = (now, forward_info)

    def motion_unclear(self, now):
        o = self.observed
        return o is None or not 0 <= now - o[0] <= self.lim.sensor_timeout or o[1] is None or o[1] < LOW_FORWARD_INFO

    def motion_pose(self, now, x, y):
        if finite(x, y) and self.quality_ok(now):
            self.judge.lidar(now, x, y)

    def command(self, now, vx, vy, vz, wx, wy, wz):
        if finite(now):
            self.quiet_ref = now
        if not finite(now, vx, vy, vz, wx, wy, wz):
            self.latch('cmd:NOT_FINITE')
            return
        if abs(vx) > self.lim.max_vx + 1e-3 or abs(wz) > self.lim.max_wz + 1e-3 or max(abs(vy), abs(vz), abs(wx), abs(wy)) > 1e-3:
            self.latch('cmd:OUT_OF_RANGE')
            return
        self.cmd = (now, float(vx), float(wz))
        if abs(vx) <= 1e-3 and abs(wz) <= 1e-3:
            self.need_zero = False

    # 학습 메모: Twist에는 발행 시각이 없어 '새 메시지로 반복 발행된 옛 명령'은 내용으로 가릴 수 없다.
    # 그래서 명령의 유효기간을 기존 관리 기능에 묶는다 — ① Agent의 Lease·임무 세션(authority) ② 명령 출처의 발행(origin).
    def authority(self, now, granted):
        """true: 지금부터 AUTHORITY_TIMEOUT_S 동안 허용. false: 의도한 보류(PAUSE·STOP 등) → 래치 없이 즉시 0."""
        if not finite(now) or type(granted) is not bool:
            self.latch('authority:INVALID_DATA')
            self.auth = None
            return
        self.auth = (now, granted)
        if not granted:
            self.cmd = None
            self._end_backoff(now, 'AUTHORITY_WITHDRAWN')

    def authority_ok(self, now):
        a = self.auth
        return a is not None and a[1] and 0 <= now - a[0] <= AUTHORITY_TIMEOUT_S

    def origin(self, now):
        if finite(now):
            self.origin_at = now

    def origin_ok(self, now):
        return self.origin_at is not None and 0 <= now - self.origin_at <= ORIGIN_TIMEOUT_S

    def base_guard(self, now, guarded):
        """하위 드라이버가 guarded_motion=true(자체 250 ms 시한)로 돌고 있는지의 확인 결과."""
        self.base_at = now if guarded is True and finite(now) else None

    def set_estop(self, now, active):
        """true는 즉시 래치. 마지막 true 뒤 estop_hold 동안(또는 false를 받을 때까지) '눌림'으로 보아 해제를 거부한다.
        true만 한 번 보내는 쪽(웹 Agent)도, 눌린 동안 계속 보내는 쪽(장치)도 쓸 수 있다."""
        if active:
            self.estop_at = now
            self.latch('estop')
        else:
            self.estop_at = None

    def estop_active(self, now):
        return self.estop_at is not None and (not finite(now) or now - self.estop_at < self.lim.estop_hold)

    def set_foreign_publisher(self, present):
        self.foreign = bool(present)
        if self.foreign:
            self.latch('output:FOREIGN_PUBLISHER')

    # ---- 판정
    def faults(self, now):
        f = []
        for name in self.lim.required:
            s = self.sensors.get(name)
            if s is None or not now - s[0] <= self.lim.sensor_timeout:
                f.append(f'{name}:STALE')
        if self.estop_active(now):
            f.append('estop')
        if self.foreign:
            f.append('output:FOREIGN_PUBLISHER')
        if self.lim.require_base_guard and (self.base_at is None or not 0 <= now - self.base_at <= BASE_GUARD_TIMEOUT_S):
            f.append('base:NOT_GUARDED')
        return f

    def step(self, now):
        """주기 호출. 내보낼 (vx, wz)를 돌려준다. 어떤 예외 상황도 (0,0) 쪽으로 닫는다."""
        if not finite(now):
            self.latch('clock:NOT_FINITE')
            return ZERO
        previous, self.last_step = self.last_step, now
        if previous is not None and now - previous > LOOP_STALL_S and self.state == NORMAL:
            self.latch('internal:LOOP_STALL')    # 멈춘 동안 쌓인 명령·입력을 믿지 않는다
            return ZERO
        f = self.faults(now)
        live = self.cmd is not None and 0 <= now - self.cmd[0] <= self.lim.cmd_timeout
        moving_cmd = live and (abs(self.cmd[1]) > 1e-3 or abs(self.cmd[2]) > 1e-3)
        if not live:
            self.cmd = None
        if self.quiet_ref is None:
            self.quiet_ref = now
        elif now - self.quiet_ref >= self.lim.cmd_timeout:
            self.need_zero = False           # 해제·시작·마지막 명령 뒤 충분한 침묵도 '새 명령을 기다리는 상태'로 본다
        if self.state == INIT:
            if f:
                self.healthy_since = None
                self.reasons = f
            elif self.healthy_since is None:
                self.healthy_since = now
            if self.healthy_since is not None and now - self.healthy_since >= self.lim.arm_hold and not moving_cmd and not self.need_zero:
                self.state, self.reasons = NORMAL, []
            return ZERO
        if self.state == LATCHED:
            return ZERO
        if f:
            self.latch(f[0])
            for r in f[1:]:
                self.latch(r)
            return ZERO
        if self.lim.require_authority and self.auth is not None and self.auth[1] and not self.authority_ok(now):
            self.latch('authority:LOST')         # 허용 중이던 신호가 끊김(Agent 종료·정지) → 사람의 reset 필요
            return ZERO
        if self.backoff is not None:
            # 여기까지 왔다면 고장·비상정지·권한 상실이 없다. 상위 명령은 무시하고 고정 속도의 직선 후진만 낸다.
            t0, x0, y0, yaw0 = self.backoff
            if self.lim.require_authority and not self.authority_ok(now):
                self._end_backoff(now, 'AUTHORITY_WITHDRAWN')
                return ZERO
            _, x, y, yaw = self.pose
            moved = -((x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0))
            side = abs(-(x - x0) * math.sin(yaw0) + (y - y0) * math.cos(yaw0))
            turned = abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
            why = ('DONE' if moved >= self.backoff_target else 'TIME_LIMIT' if now - t0 >= BACKOFF_TIME else
                   'DRIFT' if side > 0.08 or turned > 0.35 or moved < -0.05 else None)
            if why:
                self._end_backoff(now, why)
                return ZERO
            return (-BACKOFF_SPEED, 0.0)
        if self.settle_until is not None:
            if now < self.settle_until:
                self.cmd = None
                self.judge.reset()
                self.unclear_since = None
                return ZERO
            self.settle_until = None
        held = self.lim.require_authority and not (self.authority_ok(now) and self.origin_ok(now))
        if not live or self.need_zero or held:
            self.judge.reset()
            self.unclear_since = None
            self.stall_suspect = False
            return ZERO
        # 후진 차단, 그리고 하위 드라이버 한도(0.15 m/s, 0.5 rad/s)를 넘지 않게 자른다
        vx = min(max(0.0, self.cmd[1]), self.lim.max_vx)
        wz = min(max(self.cmd[2], -self.lim.max_wz), self.lim.max_wz)
        cause = None
        if 'motion' in self.lim.required:
            if self.judge.update(now, vx, wz) is not None:
                cause = 'stall'
            # 전진 명령 중인데 LiDAR로 앞뒤 이동을 확인할 수 없으면 '안 걸렸다'고 말할 근거가 없다.
            if vx >= self.judge.cmd_vx_thresh and self.motion_unclear(now):
                if self.unclear_since is None:
                    self.unclear_since = now
                if cause is None and now - self.unclear_since >= UNCERTAIN_HOLD_S:
                    cause = 'stall_uncertain'
            else:
                self.unclear_since = None
        self.stall_suspect = cause is not None
        if cause and self.lim.stall_latch and (cause != 'stall_uncertain' or self.lim.uncertain_latch) and (cause != 'stall' or self.lim.stall_judge_latch):
            self.latch(cause)
            return ZERO
        return (vx, wz)

    def reset(self, now):
        """(성공 여부, 사유). 해제는 INIT으로 돌아갈 뿐이며 곧바로 움직이지 않는다."""
        if self.state != LATCHED:
            return False, 'NOT_LATCHED'
        f = self.faults(now)
        if f:
            return False, 'FAULT_PRESENT:' + ','.join(f)
        if self.cmd is not None and 0 <= now - self.cmd[0] <= self.lim.cmd_timeout and (abs(self.cmd[1]) > 1e-3 or abs(self.cmd[2]) > 1e-3):
            return False, 'MOTION_COMMAND_PRESENT'
        self.state, self.reasons, self.healthy_since, self.cmd, self.need_zero = INIT, [], None, None, True
        self.judge.reset()
        self.unclear_since = None
        self.stall_suspect = False
        self.quiet_ref = now
        self.backoff = None
        self.settle_until = None
        self.trail.clear()                   # 횟수·누적 거리 한도는 남긴다
        self.auth = None                     # 해제 전의 권한은 버린다 → 새 허용 신호가 와야 움직인다
        return True, 'RESET_TO_INIT'
