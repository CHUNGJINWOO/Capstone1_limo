"""[Claude-06 12-02 후보] robot_localization 앞의 입력 관문(ROS 없는 순수 로직).
재사용: Claude-04 EKF 후보 ekf_adapter_core.py(e3ee910c)의 검사 순서를 바탕으로 바퀴·IMU만 남기고 vy 상한을 추가했다.
왜 필요한가: robot_localization 3.6.0은 측정값의 NaN은 빼지만 **공분산의 NaN·inf는 검사하지 않아** 메시지 하나로 출력이 영구 NaN이 된다
(12-02 격리 실행 확인). 그래서 입력 메시지를 넘기지 않고, 검사한 값 + 고정 공분산으로 **새 메시지를 만든다**.
단위 m/s, rad/s, 분산은 제곱. 분산은 실차 bag의 센서 간 차이에서 잡은 후보 값(참값 아님)."""
import math

BOUNDS = {'vx': 0.6, 'vy': 0.05, 'wz_wheel': 3.0, 'wz_imu': 4.0}     # 이 로봇의 명령 한계보다 넓은 물리 범위. 차동 구동 vy는 0이어야 한다
MAX_AGE_S, FUTURE_S = 0.5, 0.1
WHEEL_VAR = {'vx': 9.0e-4, 'vy': 1.0e-4}
IMU_WZ_VAR = 4.0e-4
TIMEOUT_S = 0.3
FRAMES = {'wheel': ('odom', ('base_link', 'base_footprint')), 'imu': ('imu_link', 'base_footprint')}


class Gate:
    def __init__(self):
        self.last_stamp, self.last_rx, self.counts = {}, {}, {}

    def count(self, key):
        self.counts[key] = self.counts.get(key, 0) + 1

    def _accept(self, src, stamp_ns, now_ns, rx_s, checks):
        if not all(type(v) in (int, float) and math.isfinite(v) for v, _ in checks):
            why = 'NOT_FINITE'
        elif any(abs(v) > lim for v, lim in checks):
            why = 'OUT_OF_RANGE'
        elif now_ns - stamp_ns > MAX_AGE_S * 1e9:
            why = 'OLD'
        elif stamp_ns - now_ns > FUTURE_S * 1e9:
            why = 'FUTURE'
        elif stamp_ns <= self.last_stamp.get(src, 0):
            why = 'NON_MONOTONIC'
        else:
            self.last_stamp[src], self.last_rx[src] = stamp_ns, rx_s
            self.count(src + ':OK')
            return True
        self.count(src + ':' + why)
        return False

    def wheel(self, frame_id, child, stamp_ns, now_ns, rx_s, vx, vy, wz):
        if frame_id != FRAMES['wheel'][0] or child not in FRAMES['wheel'][1]:
            self.count('wheel:FRAME')
            return None
        if not self._accept('wheel', stamp_ns, now_ns, rx_s, ((vx, BOUNDS['vx']), (vy, BOUNDS['vy']), (wz, BOUNDS['wz_wheel']))):
            return None
        return {'vx': float(vx), 'vy': float(vy), 'var_vx': WHEEL_VAR['vx'], 'var_vy': WHEEL_VAR['vy']}

    def imu(self, frame_id, stamp_ns, now_ns, rx_s, wz):
        if frame_id not in FRAMES['imu']:
            self.count('imu:FRAME')
            return None
        if not self._accept('imu', stamp_ns, now_ns, rx_s, ((wz, BOUNDS['wz_imu']),)):
            return None
        return {'wz': float(wz), 'var_wz': IMU_WZ_VAR}

    def health(self, rx_s):
        bad = [s.upper() + '_MISSING_OR_STALE' for s in ('wheel', 'imu') if s not in self.last_rx or rx_s - self.last_rx[s] > TIMEOUT_S]
        return not bad, bad
