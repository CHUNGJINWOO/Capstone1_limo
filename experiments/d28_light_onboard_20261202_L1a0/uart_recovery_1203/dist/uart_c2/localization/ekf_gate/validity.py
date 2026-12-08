"""[UART 복구 후보] 위치추정 유효성 래치(ROS 없는 순수 로직).

학습 메모
  * EKF는 입력이 끊겨도 마지막 속도로 위치를 계속 만들어 낸다. 그 사이 로봇이 실제로 어떻게 움직였는지는 아무도 재지 않았으므로,
    입력이 다시 들어와도 그 뒤의 odom 위치는 '이전 지도와 이어진다'고 믿을 수 없다. 끊김을 속도 0으로 지어내 EKF에 넣지도 않는다.
  * 그래서 상태를 셋으로 나눈다.  STARTING(아직 입력이 안정되지 않음) → VALID → INVALID(공백 발생, 스스로 풀리지 않음)
  * INVALID에서 VALID로는 '위치 기준을 새로 잡았다'는 증거가 있어야 한다.
      맵핑: SLAM이 새 인스턴스(= 빈 지도)로 바뀜.   지도 기반 주행: 입력이 다시 안정된 뒤 새 초기 위치(/initialpose)를 받음.
    통신 복구(드라이버 재연결)만으로는 풀리지 않고, VALID가 되어도 주행 재개는 안전 래치 해제와 새 임무가 따로 필요하다.
"""
STARTING, VALID, INVALID = 'STARTING', 'VALID', 'INVALID'
# 12-03 MC 2F rosbag의 정상 구간 최대 수신 간격 0.345 s, MC 1F는 0.028 s. 측정이 빠진 최소 사건은 0.52 s였다.
INVALIDATE_S = 0.45
HEALTHY_HOLD_S = 2.0


class Validity:
    def __init__(self):
        self.state, self.reason, self.epoch = STARTING, '', 0
        self.healthy_since = None
        self.slam_at_loss = None        # 무효가 된 순간의 SLAM 인스턴스 식별값(맵핑이 아니면 None)
        self.slam_last = None
        self.pose_after = False

    def slam(self, ident):
        """현재 /map을 내는 slam_toolbox 인스턴스 식별값. 없으면 None."""
        if ident is not None:
            self.slam_last = ident

    def initial_pose(self, now):
        # 입력이 안정된 뒤에 받은 것만 센다(끊긴 동안에 보낸 위치는 이후의 미측정 이동을 반영하지 못한다)
        if self.state == INVALID and self.healthy_since is not None and now - self.healthy_since >= HEALTHY_HOLD_S:
            self.pose_after = True

    def lose(self, reason):
        if self.state != INVALID:
            self.epoch += 1
            self.slam_at_loss = self.slam_last
            self.state, self.reason = INVALID, reason
        self.pose_after = False         # 다시 끊기면 이전 증거는 버린다
        self.healthy_since = None

    def step(self, now, ages, slam_ident, ekf_ok=True):
        """ages: {'wheel': 마지막으로 통과한 측정 뒤 지난 초 또는 None, 'imu': ...}. 반환: 상태 문자열."""
        self.slam(slam_ident)
        missing = [k for k, v in ages.items() if v is None or v > INVALIDATE_S]
        if not ekf_ok:
            missing.append('ekf_nonfinite')
        if missing:
            if self.state == STARTING:
                self.healthy_since = None
            else:
                self.lose('input gap: ' + ','.join(sorted(missing)))
            return self.state
        if self.healthy_since is None:
            self.healthy_since = now
        if now - self.healthy_since < HEALTHY_HOLD_S:
            return self.state
        if self.state == STARTING:
            self.state = VALID
        elif self.state == INVALID:
            if self.slam_at_loss is not None:
                fresh = slam_ident is not None and slam_ident != self.slam_at_loss
            else:
                fresh = self.pose_after
            if fresh:
                self.state, self.reason, self.pose_after = VALID, '', False
        return self.state

    def need(self):
        if self.state != INVALID:
            return ''
        return 'NEW_SLAM_MAP' if self.slam_at_loss is not None else 'NEW_INITIAL_POSE'
