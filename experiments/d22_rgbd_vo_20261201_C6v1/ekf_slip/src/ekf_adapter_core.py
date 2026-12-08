"""[EKF 후보 2026-12-01] robot_localization 입력 변환·거부·건강 판정(ROS를 쓰지 않는 순수 로직).

[기능] 바퀴 odom·IMU·LiDAR ICP odom을 EKF에 넣기 전에 (1) 쓸 축만 남기고 공분산을 정하며 (2) 잘못된 표본을 버리고
  (3) 필요한 입력이 모두 살아 있는지 판정한다. STALL 판단·주행 허가와는 무관하다.
[입력 구성] 'full' = 바퀴 vx·vy + IMU z 각속도 + ICP vx·z 각속도(속도만).  'icp' = ICP vx·vy·z 각속도만(명시 선택).
  같은 정보를 두 번 넣지 않는다: ICP 위치(pose)는 속도의 원본이라 쓰지 않고, 바퀴 yaw·wz와 IMU 방향각은 출처가 확인되지 않아 쓰지 않는다.
[원리·단위] 속도 m/s, 각속도 rad/s, 분산은 그 제곱. 분산 값은 11-13·11-19 실차 bag의 정지 잡음·센서 간 차이에서 잡은 후보 값이다
  (참값 없는 불일치라 센서 정확도가 아니다). 전방 정보 비율이 낮으면(평행 벽) 'full'에서는 ICP vx 분산을 크게 해 바퀴를 따른다.
[한계] 바퀴가 헛도는 걸림에서는 위치가 일부 전진할 수 있다. 값은 실차 폐루프에서 확인하지 않았다.
"""
from __future__ import annotations

import math

import numpy as np

MODES = {'full': ('wheel', 'imu', 'icp'), 'icp': ('icp',)}
TIMEOUT_S = {'wheel': 0.3, 'imu': 0.3, 'icp': 0.5}     # 마지막으로 받아들인 표본의 수신 뒤 허용 시간
MAX_AGE_S = 0.5                                        # 표본 시각이 이보다 오래되면 버림(Fence의 odom 한도와 같음)
FUTURE_S = 0.1
BOUNDS = {'wheel': (0.6, None), 'imu': (None, 4.0), 'icp': (0.6, 2.0)}   # (|vx| 상한, |wz| 상한): 이 구성의 명령 한계보다 넓은 물리 범위
WHEEL_VAR = {'vx': 9.0e-4, 'vy': 1.0e-4}              # vy는 차동 구동의 구속(측정값 0)
IMU_WZ_VAR = 4.0e-4                                    # 드라이버의 1e-6은 과신
ICP_VAR = {'vx': 2.5e-3, 'vy': 2.5e-3, 'wz': 3.6e-3}
DEGENERATE_VX_VAR = 1.0
LOW_FORWARD_INFO = 0.01                                # d23 stall_motion의 값과 같음


def forward_information(ranges, angle_min, angle_increment, range_min, range_max, half=4, max_step=0.30):
    """스캔 한 장의 표면 법선에서 전방(x) 정보 비율 Σnx²/N. 직선 조각이 20개 미만이면 None.

    d23_stall_motion_20261201_C3m1/candidate/safety/stall_motion.py의 같은 이름 함수를 옮긴 것(그 파일은 바꾸지 않는다).
    """
    r = np.asarray(ranges, dtype=float)
    width = 2 * half + 1
    if r.size < width + 2:
        return None
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    angles = angle_min + angle_increment * np.arange(r.size)
    safe = np.where(ok, r, 0.0)
    pts = np.stack([safe * np.cos(angles), safe * np.sin(angles)], 1)
    view = np.lib.stride_tricks.sliding_window_view
    start = slice(0, r.size - 2 * half)
    all_ok = view(ok, width)[start].all(1)
    steps = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    smooth = view(steps, width - 1)[start].max(1) <= max_step
    windows = np.moveaxis(view(pts, width, axis=0), -1, 1)[all_ok & smooth]
    if not len(windows):
        return None
    centered = windows - windows.mean(1, keepdims=True)
    cov = np.einsum('nki,nkj->nij', centered, centered) / (width - 1)
    values, vectors = np.linalg.eigh(cov)
    straight = (values[:, 1] > 0) & (values[:, 0] <= 0.2 * values[:, 1])
    if straight.sum() < 20:
        return None
    normals = vectors[straight, :, 0]
    return float(np.mean(normals[:, 0] ** 2))


class Adapter:
    def __init__(self, mode: str):
        if mode not in MODES:
            raise ValueError("ekf 입력 구성은 'full' 또는 'icp': %r" % mode)
        self.mode = mode
        self.required = MODES[mode]
        self.last_stamp = {}
        self.last_rx = {}
        self.counts = {}
        self.info = {}                                  # 스캔 시각[ns] → 전방 정보 비율(None=계산 불가)
        self.degenerate = False

    def _count(self, key):
        self.counts[key] = self.counts.get(key, 0) + 1

    def scan(self, stamp_ns: int, value):
        self.info[stamp_ns] = value
        while len(self.info) > 50:
            del self.info[next(iter(self.info))]

    def _accept(self, source, stamp_ns, now_ns, rx_s, vx=None, wz=None, extra=()):
        if source not in self.required:
            self._count(source + ':NOT_IN_MODE')
            return False
        vx_max, wz_max = BOUNDS[source]
        values = [v for v in (vx, wz, *extra) if v is not None]
        if not all(math.isfinite(v) for v in values):
            reason = 'NOT_FINITE'
        elif (vx_max is not None and abs(vx) > vx_max) or (wz_max is not None and wz is not None and abs(wz) > wz_max):
            reason = 'OUT_OF_RANGE'
        elif (now_ns - stamp_ns) > MAX_AGE_S * 1e9:
            reason = 'OLD'
        elif (stamp_ns - now_ns) > FUTURE_S * 1e9:
            reason = 'FUTURE'
        elif stamp_ns <= self.last_stamp.get(source, 0):
            reason = 'NON_MONOTONIC'
        else:
            self.last_stamp[source] = stamp_ns
            self.last_rx[source] = rx_s
            self._count(source + ':OK')
            return True
        self._count(source + ':' + reason)
        return False

    def wheel(self, stamp_ns, now_ns, rx_s, vx, vy):
        """→ {'vx','vy','var_vx','var_vy'} 또는 None."""
        if not self._accept('wheel', stamp_ns, now_ns, rx_s, vx=vx, extra=(vy,)):
            return None
        return {'vx': vx, 'vy': vy, 'var_vx': WHEEL_VAR['vx'], 'var_vy': WHEEL_VAR['vy']}

    def imu(self, stamp_ns, now_ns, rx_s, wz):
        if not self._accept('imu', stamp_ns, now_ns, rx_s, wz=wz):
            return None
        return {'wz': wz, 'var_wz': IMU_WZ_VAR}

    def icp(self, stamp_ns, now_ns, rx_s, vx, vy, wz):
        if not self._accept('icp', stamp_ns, now_ns, rx_s, vx=vx, wz=wz, extra=(vy,)):
            return None
        info = self.info.get(stamp_ns)
        if stamp_ns not in self.info:
            self._count('icp:NO_SCAN_FOR_STAMP')
        self.degenerate = info is not None and info < LOW_FORWARD_INFO
        var_vx = ICP_VAR['vx']
        if self.degenerate:
            self._count('icp:DEGENERATE')
            if self.mode == 'full':                     # 'icp' 구성에는 대신할 vx가 없어 키우지 않고 표시만 한다
                var_vx = DEGENERATE_VX_VAR
        return {'vx': vx, 'vy': vy, 'wz': wz, 'var_vx': var_vx, 'var_vy': ICP_VAR['vy'], 'var_wz': ICP_VAR['wz']}

    def health(self, rx_s: float):
        """→ (ok, reasons). 필요한 입력이 하나라도 없거나 늦으면 ok=False(다른 구성으로 조용히 바꾸지 않는다)."""
        reasons = [s.upper() + '_MISSING_OR_STALE' for s in self.required
                   if s not in self.last_rx or rx_s - self.last_rx[s] > TIMEOUT_S[s]]
        return not reasons, reasons


class OutputGuard:
    """ingress가 EKF 출력을 /odom_nav2·TF로 내보내기 전의 확인: 최신 건강 보고와 불연속."""
    HEALTH_TIMEOUT_S = 0.3
    JUMP_M = 0.3
    JUMP_RAD = 0.5
    JUMP_DT_S = 0.5

    def __init__(self):
        self.health_ok = False
        self.health_rx = None
        self.last = None                                # (stamp_ns, x, y, yaw)

    def health(self, ok: bool, rx_s: float):
        self.health_ok, self.health_rx = bool(ok), rx_s

    def check(self, stamp_ns, x, y, yaw, rx_s):
        """→ None(통과) 또는 사유. 'EKF_JUMP'만 호출자가 차단으로 다룬다."""
        if self.health_rx is None or rx_s - self.health_rx > self.HEALTH_TIMEOUT_S:
            return 'EKF_HEALTH_STALE'
        if not self.health_ok:
            return 'EKF_UNHEALTHY'
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return 'EKF_NOT_FINITE'
        if self.last is not None:
            ls, lx, ly, lyaw = self.last
            if stamp_ns <= ls:
                return 'EKF_NON_MONOTONIC'
            dyaw = math.atan2(math.sin(yaw - lyaw), math.cos(yaw - lyaw))
            if (stamp_ns - ls) <= self.JUMP_DT_S * 1e9 and (math.hypot(x - lx, y - ly) > self.JUMP_M or abs(dyaw) > self.JUMP_RAD):
                return 'EKF_JUMP'
        self.last = (stamp_ns, x, y, yaw)
        return None
