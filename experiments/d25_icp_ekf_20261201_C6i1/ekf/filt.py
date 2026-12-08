"""robot_localization 속도 융합의 오프라인 근사(numpy). ROS·ekf_node 아님 → validate.py로 이전 실제 ekf_node 결과와 대조한다.
상태 [x, y, yaw, vx, vy, wz], 측정은 속도만(바퀴 vx·vy, ICP vx·wz, IMU wz), 표본 시각 순. 과정 잡음은 robot_localization 기본값(대각, 초당)."""
import math
import numpy as np

Q = np.array([0.05, 0.05, 0.06, 0.025, 0.025, 0.02])


class Filt:
    def __init__(self):
        self.s = np.zeros(6); self.P = np.eye(6) * 1e-9; self.t = None

    def predict(self, t):
        if self.t is None:
            self.t = t; return
        dt = t - self.t
        if dt <= 0:
            return
        x, y, a, vx, vy, w = self.s
        c, s = math.cos(a), math.sin(a)
        self.s = np.array([x + (c * vx - s * vy) * dt, y + (s * vx + c * vy) * dt, a + w * dt, vx, vy, w])
        F = np.eye(6)
        F[0, 2] = (-s * vx - c * vy) * dt; F[0, 3] = c * dt; F[0, 4] = -s * dt
        F[1, 2] = (c * vx - s * vy) * dt; F[1, 3] = s * dt; F[1, 4] = c * dt
        F[2, 5] = dt
        self.P = F @ self.P @ F.T + np.diag(Q) * dt
        self.t = t

    def update(self, t, idx, z, var, gate=None):
        self.predict(t)
        H = np.zeros((len(idx), 6))
        for i, j in enumerate(idx):
            H[i, j] = 1.0
        R = np.diag(var); inn = np.asarray(z) - self.s[idx]
        S = H @ self.P @ H.T + R
        if gate is not None and inn @ np.linalg.solve(S, inn) >= gate ** 2:
            return False
        K = self.P @ H.T @ np.linalg.inv(S)
        self.s = self.s + K @ inn
        I = np.eye(6) - K @ H
        self.P = I @ self.P @ I.T + K @ R @ K.T
        return True
