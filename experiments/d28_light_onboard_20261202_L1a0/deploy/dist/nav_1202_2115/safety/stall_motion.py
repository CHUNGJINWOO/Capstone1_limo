"""[후보 v6s2, 2026-12-01] Safety Gate의 STALL 판정에 **감지를 더하는** 계산. ROS에 의존하지 않는다(단위 시험 가능).

학습 메모 — 왜 세 가지가 필요한가
  1. 순이동 판정: 기존 판정은 '짧은 속도 표본이 1.5 s 내내 문턱 미만'이어야 한다. 위치 잡음 표본 하나가 문턱을 넘으면
     처음부터 다시 잰다. 창의 처음과 끝 위치 차(순이동)를 보면 잡음은 한 번만 들어가고, 실제 이동은 시간만큼 쌓인다.
     바퀴 값을 요구하지 않으므로 모터가 멈춰 바퀴가 돌지 않는 걸림도 대상이 된다.
  2. 회전 판정: 제자리 회전은 전진 명령이 0이라 기존 판정이 아예 평가되지 않는다. 자이로는 차체가 실제로 도는지를
     바퀴와 따로 알려 준다. 명령한 회전의 일부(비율)도 돌지 못하면 걸림으로 본다.
  3. 상태 표시: '정상'이라고 말할 근거가 없는 경우(센서 고장, 평행 벽처럼 LiDAR가 전진을 못 보는 곳, 센서끼리 불일치)를
     '판정 불확실'로 구분해 보여 준다. 표시일 뿐이며 어떤 정지 조건도 풀지 않는다.
이 모듈은 '멈춰야 하는가'를 알려 줄 뿐이다. 바퀴 odom이나 EKF 출력만으로 '움직였다'고 판단하는 경로는 없다.
"""
import math
from collections import deque

import numpy as np

ROT_CMD_MIN = 0.2            # 회전 판정을 하는 최소 명령 |wz| [rad/s]
ROT_WINDOW_S = 1.5           # 회전 판정 창 [s] (기존 전진 확정 시간과 같다)
LOW_FORWARD_INFO = 0.01      # 전방 관측 정보 비율이 이보다 작으면 '불확실'(평행 벽류)
EPS = 0.05                   # 10 Hz 수신 흔들림 여유 [s]


def forward_information(ranges, angle_min, angle_increment, range_min, range_max, half=4, max_step=0.30):
    """스캔 한 장의 표면 법선에서 전방(x) 정보 비율 Σnx²/N을 낸다. 직선 조각이 20개 미만이면 None.

    integ/field/stall_site_check.py의 반복문 계산과 같은 값을 배열 연산으로 낸다(Safety Gate의 10 Hz 부담을 줄이려고).
    값이 0에 가까우면 보이는 면이 모두 진행 방향과 나란해 앞뒤 이동을 스캔으로 알 수 없다.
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
    start = slice(0, r.size - 2 * half)                     # 창의 시작 번호 0 .. N-width
    all_ok = view(ok, width)[start].all(1)
    steps = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    smooth = view(steps, width - 1)[start].max(1) <= max_step
    # 반복문판과 같은 범위(중심 번호 half .. N-half-1): 마지막 창까지 포함한다.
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


class MotionJudge:
    """시간 t[s]는 Safety Gate의 시계. 입력: LiDAR odom 위치, 자이로 z, 실제로 내보내려는 명령(vx, wz)."""

    def __init__(self, displacement_window=0.0, rotation_ratio=0.0, cmd_vx_thresh=0.075, speed_thresh=0.025):
        if not (displacement_window == 0.0 or 1.0 <= displacement_window <= 3.0):
            raise ValueError('stall_displacement_window_sec은 0(끔) 또는 1.0~3.0: %r' % displacement_window)
        if not (rotation_ratio == 0.0 or 0.1 <= rotation_ratio <= 0.6):
            raise ValueError('stall_rotation_ratio는 0(끔) 또는 0.1~0.6: %r' % rotation_ratio)
        self.disp_w, self.rot_ratio = float(displacement_window), float(rotation_ratio)
        self.cmd_vx_thresh, self.speed_thresh = float(cmd_vx_thresh), float(speed_thresh)
        self.poses = deque()                       # (t, x, y)
        self.gyro = deque()                        # (t, gz)
        self.last_imu_t = None
        self.reset()

    def reset(self):
        """판정 중이던 '명령이 이어진 시간'만 지운다. 센서 기록은 남긴다."""
        self.fwd_since = None
        self.rot_since, self.rot_sign, self.rot_cmds = None, 0, deque()
        self.detail = {}

    # ---- 입력
    def lidar(self, t, x, y):
        self.poses.append((t, x, y))
        while self.poses and t - self.poses[0][0] > max(self.disp_w, 1.0) + 1.0:
            self.poses.popleft()

    def imu(self, t, gz):
        if not math.isfinite(gz):
            return
        self.last_imu_t = t
        self.gyro.append((t, gz))
        while self.gyro and t - self.gyro[0][0] > ROT_WINDOW_S + 1.0:
            self.gyro.popleft()

    def gyro_mean(self, t, window):
        """[t-window, t]의 평균 gz. 표본이 10개 미만이거나 창의 80 %를 덮지 못하면 None(판정에 쓰지 않는다)."""
        part = [(s, g) for s, g in self.gyro if t - window - EPS <= s <= t + EPS]
        if len(part) < 10 or part[-1][0] - part[0][0] < 0.8 * window:
            return None
        return sum(g for _, g in part) / len(part)

    def displacement(self, t, since):
        """since 이후(최대 창 길이)의 처음·끝 위치 거리와 걸린 시간. 자료가 부족하면 None."""
        lo = max(since, t - self.disp_w) - EPS
        part = [p for p in self.poses if lo <= p[0] <= t + EPS]
        if len(part) < 2:
            return None
        (t0, x0, y0), (t1, x1, y1) = part[0], part[-1]
        return (math.hypot(x1 - x0, y1 - y0), t1 - t0) if t1 > t0 else None

    # ---- 판정
    def update(self, t, cmd_vx, cmd_wz):
        """걸림으로 확정하면 사유 문자열, 아니면 None. cmd는 시한·후진 제한을 적용한 뒤의 값."""
        self.detail = {}
        if self.disp_w > 0.0:
            if cmd_vx >= self.cmd_vx_thresh:
                if self.fwd_since is None:
                    self.fwd_since = t
                moved = self.displacement(t, self.fwd_since)
                elapsed = t - self.fwd_since
                if moved:
                    dist, span = moved
                    self.detail.update(fwd_elapsed=round(elapsed, 2), displacement=round(dist, 4), span=round(span, 2))
                    below = dist < self.speed_thresh * span
                    self.detail['fwd_suspect'] = bool(below and elapsed >= 0.5)
                    if below and elapsed >= self.disp_w and span >= 0.9 * self.disp_w:
                        return 'forward_displacement'
            else:
                self.fwd_since = None
        if self.rot_ratio > 0.0:
            sign = 0 if abs(cmd_wz) < ROT_CMD_MIN else (1 if cmd_wz > 0 else -1)
            if sign != self.rot_sign:
                self.rot_sign, self.rot_since = sign, (t if sign else None)
                self.rot_cmds.clear()
            if self.rot_since is not None:
                self.rot_cmds.append((t, abs(cmd_wz)))
                while t - self.rot_cmds[0][0] > ROT_WINDOW_S:
                    self.rot_cmds.popleft()
                elapsed = t - self.rot_since
                window = min(elapsed, ROT_WINDOW_S)
                mean = self.gyro_mean(t, window) if window >= 0.5 else None
                if mean is not None:
                    command = sum(c for _, c in self.rot_cmds) / len(self.rot_cmds)
                    below = mean * sign < self.rot_ratio * command
                    self.detail.update(rot_elapsed=round(elapsed, 2), gyro_mean=round(mean, 3), rot_cmd=round(command, 3), rot_suspect=bool(below))
                    if below and elapsed >= ROT_WINDOW_S:
                        return 'rotation_gyro'
        return None


def assess(judge, t, *, state, cause, cmd_vx, cmd_wz, lidar_speed, wheel_vx, wheel_wz, wheel_thresh, forward_info, faults):
    """표시용 상태. state: 'normal'|'pending'|'latched'|'blocked'(센서 fail-safe·준비 중). 반환 {'label', 'reasons'}."""
    if state == 'latched':
        return {'label': 'stall_latched', 'reasons': [cause or 'unknown']}
    if state == 'blocked':
        return {'label': 'uncertain', 'reasons': ['sensor_or_safety_fault'] + list(faults)[:3]}
    thresh = judge.speed_thresh
    gyro = judge.gyro_mean(t, 0.5)
    forward = cmd_vx >= judge.cmd_vx_thresh
    rotating = abs(cmd_wz) >= ROT_CMD_MIN
    doubt = []
    if forward and forward_info is not None and forward_info < LOW_FORWARD_INFO:
        doubt.append('low_forward_observability')
    if abs(cmd_vx) < 0.02 and abs(cmd_wz) < 0.05 and (lidar_speed >= thresh or (gyro is not None and abs(gyro) >= ROT_CMD_MIN)):
        doubt.append('motion_without_command')
    if forward and lidar_speed >= thresh and abs(wheel_vx) < wheel_thresh:
        doubt.append('wheel_lidar_disagree')
    if rotating and gyro is not None and abs(gyro - wheel_wz) > max(0.15, 0.5 * abs(wheel_wz)):
        doubt.append('wheel_gyro_disagree')
    suspect = []
    if state == 'pending' or judge.detail.get('fwd_suspect'):
        suspect.append('suspect_forward')
    if judge.detail.get('rot_suspect'):
        suspect.append('suspect_rotation')
    if 'low_forward_observability' in doubt:
        return {'label': 'uncertain', 'reasons': doubt + suspect}
    if suspect:
        return {'label': suspect[0], 'reasons': suspect[1:] + doubt}
    if doubt:
        return {'label': 'uncertain', 'reasons': doubt}
    return {'label': 'normal', 'reasons': []}
