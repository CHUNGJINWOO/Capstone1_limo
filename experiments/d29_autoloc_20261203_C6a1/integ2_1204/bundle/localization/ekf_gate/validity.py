"""[12-03 밤 loc_v2] 위치추정 유효성 래치(ROS 없는 순수 로직). uart_c4의 판은 localization/ekf_gate/에 그대로 보존한다.

학습 메모 — 네 가지는 서로 다른 일이다
  1) 센서 통신 복구   : 측정이 다시 들어온다(healthy_since).
  2) EKF 추정 유효성  : EKF는 끊긴 동안의 실제 이동을 모른다. 입력이 돌아와도 odom 위치는 이전과 이어지지 않는다 → INVALID 유지.
  3) AMCL 위치 재확정 : 지도 기반 주행은 '복구 뒤에 만든 새 초기 위치' → '그 위치로 AMCL이 확정' → '사람이 눈으로 확인'을 차례로 거친다.
                        맵핑은 새 SLAM 인스턴스(빈 지도)만 인정한다.
  4) 주행 권한 복구   : VALID가 돼도 안전 래치 해제와 새 임무가 따로 필요하다(safety 노드·Agent의 기존 절차).
  * uart_c4에서는 '새 /initialpose 하나'로 INVALID가 풀렸다(Claude-06 지적). 초기 위치는 '주장'일 뿐 확인이 아니다.
  * AMCL 확정 기준은 틀린 위치도 통과시킨 기록이 있어(d29 iso_seed) 확정만으로도 풀지 않는다.
"""
STARTING, VALID, INVALID = 'STARTING', 'VALID', 'INVALID'
INVALIDATE_S = 0.45
HEALTHY_HOLD_S = 2.0
POSE_MAX_AGE_S = 3.0        # 초기 위치의 header stamp가 이보다 낡으면 증거가 아니다
POSE_FUTURE_S = 0.5
CONFIRM_FRESH_S = 1.5       # AMCL 확정 알림(심장박동)은 계속 와야 한다. 끊기면 사람 확인까지 함께 버린다(옛 확인이 되살아나지 않게)
PENDING_MAX_S = 300.0       # 받아들인 초기 위치가 이 안에 VALID에 이르지 못하면 다시
MOVE_VX, MOVE_WZ = 0.02, 0.05   # 초기 위치를 받은 뒤 이보다 크게 움직이면 그 위치의 증거는 낡았다(들어서 옮기는 것은 못 잡는다)


class Validity:
    def __init__(self, require_operator=True, require_map=False):
        self.state, self.reason, self.epoch = STARTING, '', 0
        self.require_operator = require_operator
        self.require_map = require_map      # [12-04] 지도 기반 복구: 초기 위치·확정·눈 확인을 지금 /map의 내용 지문에 묶는다
        self.map_ident = None
        self.healthy_since = None
        self.healthy_since_ns = None    # 같은 순간의 ROS 시각(초기 위치 stamp와 비교)
        self.slam_at_loss = None
        self.slam_last = None
        self.restarted = False
        self._clear_evidence()

    def _clear_evidence(self):
        self.pose_stamp = None          # 증거로 받아들인 초기 위치의 header stamp(ns)
        self.pose_at = None
        self.confirm_at = None
        self.operator_ok = False

    def slam(self, ident):
        if ident is not None:
            self.slam_last = ident
            if self.state == INVALID and self.slam_at_loss is None and self.restarted:
                self.slam_at_loss = ident      # 관문이 재시작해 이전 SLAM을 몰랐다 → 지금 것도 '낡은 지도'로 본다

    def map(self, ident):
        """지금 /map의 내용 지문(None: 없거나 발행자가 하나가 아님). 복구 증거가 있는 중에 바뀌면 증거를 버리고 새 회차."""
        if ident == self.map_ident:
            return
        self.map_ident = ident
        if self.require_map and self.state == INVALID and self.pose_stamp is not None:
            self.epoch += 1
            self._clear_evidence()

    def same_map(self, ident):
        return not self.require_map or (ident is not None and ident == self.map_ident)

    def healthy(self, now):
        return self.healthy_since is not None and now - self.healthy_since >= HEALTHY_HOLD_S

    def initial_pose(self, now, now_ns, stamp_ns, frame='map', values_ok=True):
        """반환: 증거로 받아들였는가. 어떤 새 초기 위치든 AMCL을 옮기므로, 받아들이지 않아도 이전 증거는 버린다."""
        if self.state != INVALID:
            return False
        if stamp_ns == self.pose_stamp:
            return True
        self._clear_evidence()
        if self.slam_at_loss is not None or not self.healthy(now) or frame != 'map' or not values_ok:
            return False
        if self.require_map and self.map_ident is None:
            return False
        if self.healthy_since_ns is None or stamp_ns < self.healthy_since_ns + int(HEALTHY_HOLD_S * 1e9):
            return False                # 끊긴 동안이나 안정 전에 만든 위치(늦게 도착한 것 포함)
        age = (now_ns - stamp_ns) / 1e9
        if not -POSE_FUTURE_S <= age <= POSE_MAX_AGE_S:
            return False
        self.pose_stamp, self.pose_at = stamp_ns, now
        return True

    def moved(self, vx, wz):
        if self.pose_stamp is not None and (abs(vx) > MOVE_VX or abs(wz) > MOVE_WZ):
            self._clear_evidence()

    def confirm(self, now, epoch, pose_stamp, status, map_ident=None):
        """위치 작업자의 알림. 같은 무효 회차·같은 초기 위치에 대한 CONFIRMED만 증거다. 다른 상태 알림은 증거를 거둔다."""
        self.expire(now)
        if self.state != INVALID or epoch != self.epoch or self.pose_stamp is None or pose_stamp != self.pose_stamp or not self.healthy(now):
            return False
        if status != 'CONFIRMED' or not self.same_map(map_ident):
            self.confirm_at, self.operator_ok = None, False
            return False
        self.confirm_at = now
        return True

    def confirmed(self, now):
        return self.confirm_at is not None and 0 <= now - self.confirm_at <= CONFIRM_FRESH_S

    def operator(self, now, epoch, pose_stamp, map_ident=None):
        """사람의 눈 확인. AMCL 확정이 살아 있을 때, 같은 회차·같은 위치에 대해서만."""
        self.expire(now)
        if self.state != INVALID or epoch != self.epoch or pose_stamp != self.pose_stamp or self.pose_stamp is None or not self.confirmed(now) \
                or not self.same_map(map_ident):
            return False
        self.operator_ok = True
        return True

    def lose(self, reason):
        if self.state != INVALID:
            self.epoch += 1
            self.slam_at_loss = self.slam_last
            self.state, self.reason = INVALID, reason
        elif self.healthy_since is not None:
            self.epoch += 1             # 복구 중에 또 끊겼다 → 새 회차(작업자도 이전 확정을 내린다)
        self.healthy_since = self.healthy_since_ns = None
        self._clear_evidence()          # 다시 끊기면 이전 증거는 모두 버린다

    def restart(self, reason='gate started while EKF was already running'):
        """관문이 EKF 가동 중에 (다시) 떴다 = 그 사이 EKF는 입력 없이 적분했을 수 있다."""
        if self.state == STARTING:
            self.restarted = True
            self.slam_last = None
            self.lose(reason)

    def expire(self, now):
        if self.confirm_at is not None and not self.confirmed(now):
            self.confirm_at, self.operator_ok = None, False
        if self.pose_at is not None and now - self.pose_at > PENDING_MAX_S:
            self._clear_evidence()

    def step(self, now, ages, slam_ident, ekf_ok=True, now_ns=0):
        self.slam(slam_ident)
        self.expire(now)
        missing = [k for k, v in ages.items() if v is None or v > INVALIDATE_S]
        if not ekf_ok:
            missing.append('ekf_nonfinite')
        if missing:
            if self.state == STARTING:
                self.healthy_since = self.healthy_since_ns = None
            elif self.state == VALID or self.healthy_since is not None:
                self.lose('input gap: ' + ','.join(sorted(missing)))
            return self.state
        if self.healthy_since is None:
            self.healthy_since, self.healthy_since_ns = now, now_ns
        if not self.healthy(now):
            return self.state
        if self.state == STARTING:
            self.state = VALID
        elif self.state == INVALID:
            if self.slam_at_loss is not None:
                fresh = slam_ident is not None and slam_ident != self.slam_at_loss
            else:
                fresh = slam_ident is None and self.confirmed(now) and (self.operator_ok or not self.require_operator)
            if fresh:
                self.state, self.reason, self.restarted = VALID, '', False
                self._clear_evidence()
        return self.state

    def need(self, now):
        if self.state != INVALID:
            return ''
        if self.slam_at_loss is not None:
            return 'NEW_SLAM_MAP'
        if self.pose_stamp is None:
            return 'NEW_INITIAL_POSE'
        if not self.confirmed(now):
            return 'AMCL_CONFIRM'
        return 'OPERATOR_CHECK' if self.require_operator and not self.operator_ok else 'SETTLING'
