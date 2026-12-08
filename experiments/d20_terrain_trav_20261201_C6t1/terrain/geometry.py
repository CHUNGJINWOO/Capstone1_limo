"""카메라 기하·중력 방향(ROS 없음). 연구용 — 어떤 주행·안전 경로에도 연결하지 않는다.

좌표
  base : base_footprint. x 앞, y 왼쪽, z 위 [m]. 로봇이 서 있는 접지면이 z = floor_z.
  optical : x 오른쪽, y 아래, z 앞. 깊이 d 는 optical z [m].
각 [rad]. pitch_down > 0 = 카메라가 아래를 봄.
카메라 높이·기울기는 확정 실측값이 아니다(11-30 바닥 맞춤 추정 높이 0.185 m, pitch 0.032~0.050). 전부 매개변수.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def optical_to_base(pitch_down: float, roll: float = 0.0, yaw: float = 0.0) -> np.ndarray:
    """optical → base 회전. yaw(z) · pitch(y, +면 아래) · roll(x) 순."""
    body = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])     # 수평·정면일 때
    c, s = math.cos(yaw), math.sin(yaw)
    rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return rz @ rot_y(pitch_down) @ rot_x(roll) @ body


@dataclass(frozen=True)
class Camera:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    rotation: np.ndarray            # optical → base (3×3)
    translation: np.ndarray         # base에서 카메라 원점 [m]

    def valid(self) -> bool:
        r, t = np.asarray(self.rotation, float), np.asarray(self.translation, float)
        return (self.width > 0 and self.height > 0 and self.fx > 0 and self.fy > 0 and math.isfinite(self.cx) and math.isfinite(self.cy)
                and r.shape == (3, 3) and t.shape == (3,) and np.isfinite(r).all() and np.isfinite(t).all()
                and abs(np.linalg.det(r) - 1.0) < 1e-3 and np.allclose(r @ r.T, np.eye(3), atol=1e-3))

    def rays(self, stride: int = 1) -> np.ndarray:
        """stride 간격 화소의 base 방향 벡터(optical 깊이 1당). 모양 (h, w, 3)."""
        v, u = np.mgrid[0:self.height:stride, 0:self.width:stride]
        r = np.stack(((u - self.cx) / self.fx, (v - self.cy) / self.fy, np.ones(u.shape)), axis=-1)
        return r @ np.asarray(self.rotation, float).T

    def project(self, points: np.ndarray):
        """base 점(N×3) → (u, v, 깊이). 카메라 뒤의 점은 깊이 <= 0."""
        o = (points - self.translation) @ np.asarray(self.rotation, float)
        z = o[:, 2]
        safe = np.where(z > 1e-6, z, 1.0)
        return o[:, 0] / safe * self.fx + self.cx, o[:, 1] / safe * self.fy + self.cy, z


# 11-27 평평한 바닥 기록의 CameraInfo(camera_depth_optical_frame)
INTRINSICS_1127 = dict(width=640, height=400, fx=476.46, fy=476.46, cx=318.81, cy=196.40)
# 11-30 f5depth 기록의 CameraInfo(깊이를 color 화각에 정합한 구성, camera_color_optical_frame)
INTRINSICS_1130 = dict(width=640, height=400, fx=454.83, fy=454.83, cx=330.60, cy=242.05)


def default_camera(height=0.185, pitch_down=0.04, x=0.084, intrinsics=INTRINSICS_1127, roll=0.0, floor_z=0.0) -> Camera:
    return Camera(rotation=optical_to_base(pitch_down, roll), translation=np.array([x, 0.0, floor_z + height]), **intrinsics)


class GravityEstimator:
    """IMU로 base 좌표의 '위' 방향을 추정(상보 필터). 가속도가 중력과 많이 다르면 가속도는 쓰지 않는다.

    입력: gyro [rad/s]·acc [m/s²]는 base 축(x 앞, y 왼쪽, z 위)으로 회전해 넣는다. 정지 시 acc ≈ (0,0,+g).
    출력: up(단위 벡터) 또는 None(아직 신뢰할 수 없음: 초기 정지 부족, 가속도 보정이 오래 없음, 시간 역행·공백).
    """

    def __init__(self, tau_s=1.0, g=9.80665, acc_gate=0.4, init_s=0.5, max_gap_s=0.1, max_blind_s=3.0):
        self.tau, self.g_nominal, self.gate, self.init_s, self.max_gap, self.max_blind = tau_s, g, acc_gate, init_s, max_gap_s, max_blind_s
        self.reset()

    def reset(self):
        self.up, self.t, self.acc_t, self._init, self._since = None, None, None, [], None
        self._norms, self.g = [], self.g_nominal

    def update(self, t, gyro, acc):
        gyro, acc = np.asarray(gyro, float), np.asarray(acc, float)
        if not (math.isfinite(t) and np.isfinite(gyro).all() and np.isfinite(acc).all()):
            self.reset()
            return None
        if self.t is not None and not 0 < t - self.t <= self.max_gap:
            self.reset()
        dt = 0.0 if self.t is None else t - self.t
        self.t = t
        n = float(np.linalg.norm(acc))
        # 가속도계의 척도·편향 때문에 정지 크기가 g와 다를 수 있다(실차 기록 약 10.02 m/s²). 초기화 뒤에는 그때의 크기를 기준으로 거른다.
        still = abs(n - self.g) < self.gate and float(np.linalg.norm(gyro)) < 0.05
        if self.up is None:
            if not still:
                self._init, self._norms, self._since = [], [], None
                return None
            self._since = t if self._since is None else self._since
            self._init.append(acc / n)
            self._norms.append(n)
            if t - self._since >= self.init_s and len(self._init) >= 5:
                m = np.mean(self._init, axis=0)
                self.up, self.acc_t = m / np.linalg.norm(m), t
                self.g = float(np.mean(self._norms))
            return self.up
        # 자이로 전파: 몸체가 ω로 돌면 몸체 좌표의 고정 벡터는 -ω × v
        up = self.up - np.cross(gyro, self.up) * dt
        up /= np.linalg.norm(up)
        if abs(n - self.g) < self.gate:
            k = dt / (self.tau + dt)
            up = (1 - k) * up + k * acc / n
            up /= np.linalg.norm(up)
            self.acc_t = t
        self.up = up
        if t - self.acc_t > self.max_blind:
            self.reset()
            return None
        return self.up


def slope_angles(normal: np.ndarray, up: np.ndarray):
    """지면 법선(base)과 중력 '위'(base) → (진행 방향 경사, 횡경사, 총 경사) [rad].

    진행 방향 = base x축을 수평면에 투영한 방향. 진행 경사 +면 앞이 높음. 횡경사 +면 왼쪽이 높음. 법선의 부호는 위쪽으로 맞춘다."""
    n = np.asarray(normal, float)
    u = np.asarray(up, float) / np.linalg.norm(up)
    n = n / np.linalg.norm(n)
    if n @ u < 0:
        n = -n
    f = np.array([1.0, 0.0, 0.0]) - u[0] * u
    f /= np.linalg.norm(f)
    l = np.cross(u, f)
    nu = float(n @ u)
    return (math.atan2(-float(n @ f), nu), math.atan2(-float(n @ l), nu), math.acos(max(-1.0, min(1.0, nu))))
