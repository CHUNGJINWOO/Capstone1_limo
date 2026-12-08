"""기울어진 LiDAR 가 바닥을 맞은 점을 지우는 필터(후보, 노트북 오프라인 검증용).

학습 메모
  * 2D LiDAR 평면은 로봇이 숙여지면 앞쪽 바닥을 가로지른다. 빔 a 의 수직 성분은 vz = ux*cos(a) + uy*sin(a)
    (u = 로봇 좌표에서 본 '위' 방향 단위벡터). vz<0 이면 그 빔은 아래를 향하고 바닥까지 거리는 H/(-vz) 다.
  * 지운 점은 inf 가 아니라 NaN 으로 둔다. inf 는 '그 방향이 비었다'로 해석돼 비용지도를 지울 수 있다.
    NaN 은 '관측 없음'이다. 바닥 교차점보다 충분히 가까운 반환(진짜 장애물)은 그대로 남긴다.
  * 수평 주행(기울기 < TILT_ON)에서는 아무것도 바꾸지 않는다.
  * 위치 확정/차단 기준(0.60 / 0.40·3 s)은 건드리지 않는다. 입력에서 '벽이 아닌 점'을 빼는 것뿐이다.
"""
import math
import numpy as np

H = 0.126                              # LiDAR 높이[m]: base_link 0.16 + laser_link -0.034 (TF 값)
TILT_ON = math.sin(math.radians(2.0))  # 이 이상 기울었을 때만 동작
DOWN_MIN = math.sin(math.radians(1.0)) # 빔이 이 이상 아래를 향할 때만 검사
MARGIN = 0.7                           # 바닥 교차 예상 거리의 70% 이상이면 바닥일 수 있다고 본다(단차 ±2 cm 여유)


class UpEstimator:
    """상보 필터: 자이로로 빠르게 따라가고, 가속도로 천천히 바로잡는다. 가속도만 쓰면 진동·가감속에 흔들린다."""

    def __init__(self, tau=1.0):
        self.tau, self.u, self.t = tau, None, None

    def update(self, t, acc, gyro):
        a = np.asarray(acc, float); n = np.linalg.norm(a)
        if not np.isfinite(n) or n < 1e-3:
            return self.u
        a /= n
        if self.u is None or t <= self.t or t - self.t > 0.5:
            self.u, self.t = a, t
            return self.u
        dt = t - self.t; self.t = t
        pred = self.u - np.cross(np.asarray(gyro, float), self.u) * dt   # 세계에 고정된 벡터를 회전하는 몸체에서 본 변화
        k = dt / (self.tau + dt)
        u = (1 - k) * pred + k * a
        self.u = u / np.linalg.norm(u)
        return self.u


def floor_mask(ranges, angle_min, inc, up, level):
    """지울 빔의 불리언 배열을 돌려준다. up: 현재 '위' 벡터, level: 평지 정지 때의 '위' 벡터(장착 오차 보정)."""
    r = np.asarray(ranges, float)
    dx, dy = up[0] - level[0], up[1] - level[1]
    if math.hypot(dx, dy) < TILT_ON:
        return np.zeros(r.size, bool)
    a = angle_min + np.arange(r.size) * inc
    vz = dx * np.cos(a) + dy * np.sin(a)
    down = vz < -DOWN_MIN
    limit = np.full(r.size, np.inf)
    limit[down] = MARGIN * H / -vz[down]
    return down & np.isfinite(r) & (r >= limit)
