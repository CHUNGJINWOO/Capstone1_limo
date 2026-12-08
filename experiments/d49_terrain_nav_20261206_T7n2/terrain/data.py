"""[d49] 추출 결과 읽기 · 좌표 변환 · IMU 기울기.

좌표
  optical        : x 오른쪽, y 아래, z 앞(깊이 방향)
  base_footprint : x 앞, y 왼쪽, z 위. 평지에 선 로봇의 접지면이 z=0.
  level(중력 보정) : base_footprint 를, 지금의 '위' 방향 u 가 평지 정지 때의 '위' 방향과 겹치도록 접지 원점 둘레로 돌린 것.

학습 메모
  * 카메라 장착값은 bag 의 /tf_static 사슬(camera_color_optical_frame → … → base_footprint)을 그대로 곱해 얻는다.
    따라서 여기서 나온 높이 오차에는 'TF 장착값 오차'가 포함된다. 그것을 따로 재는 것이 near_plane 이다.
  * 평지 정지 때의 가속도 방향을 기준(level)으로 삼으면 IMU 장착 기울기가 상쇄된다. 대신 그 정지 지점의 바닥이
    기울어 있으면 그만큼이 기준에 섞인다.
  * 기울기 추정은 12-05 실차 필터(UpEstimator, 상보 필터)를 그대로 가져와 쓴다(중복 구현하지 않는다).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'local_data/field_video/field1205_b9/tiltfilter'))
from tilt_scan_filter import UpEstimator  # noqa: E402

BIG = ROOT / 'local_data/d49_terrain_nav_T7n2'
LIDAR_Z = 0.126


def quat_matrix(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rotation_between(a, b):
    """단위벡터 a 를 b 로 보내는 최소 회전(로드리게스 공식)."""
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v, c = np.cross(a, b), float(a @ b)
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k / (1 + c)


class Recording:
    def __init__(self, name, tau=1.0):
        d = BIG / 'extract' / name
        self.name = name
        self.meta = json.loads((d / 'meta.json').read_text())
        s = np.load(d / 'series.npz')
        self.series = {k: s[k] for k in s.files}
        self.frames_t = self.series['frames'][:, 0]
        h, w = self.meta['shape']
        self.depth = np.memmap(d / 'depth_s2.u16', np.uint16, 'r', shape=(len(self.frames_t), h, w))
        # 카메라 → base_footprint 정적 변환 사슬
        frame, T = self.meta['camera_frame'], np.eye(4)
        while frame in self.meta['static']:
            parent, t, q = self.meta['static'][frame]
            M = np.eye(4)
            M[:3, :3], M[:3, 3] = quat_matrix(q), t
            T, frame = M @ T, parent
        if frame != 'base_footprint':
            raise ValueError('카메라 TF 가 base_footprint 에 닿지 않음: ' + frame)
        self.cam_R, self.cam_t = T[:3, :3], T[:3, 3]
        k, s_ = self.meta['k'], self.meta['stride']
        self.fx, self.fy, self.cx, self.cy = k[0], k[4], k[2], k[5]
        v, u = np.mgrid[0:h, 0:w] * s_
        self.rays = np.stack([(u - self.cx) / self.fx, (v - self.cy) / self.fy, np.ones(u.shape)], -1) @ self.cam_R.T
        self._odom()
        self._tilt(tau)

    def _odom(self):
        key = 'ekf' if len(self.series['ekf']) else 'odom'
        o = self.series[key]
        o = o[np.argsort(o[:, 0])]
        self.odom_key = key
        self.ot, self.ox, self.oy = o[:, 0], o[:, 2], o[:, 3]
        self.oyaw, self.ov, self.ow = np.unwrap(o[:, 4]), o[:, 5], o[:, 6]

    def pose(self, t):
        """odom 좌표의 (x, y, yaw). 선형 보간."""
        return np.interp(t, self.ot, self.ox), np.interp(t, self.ot, self.oy), np.interp(t, self.ot, self.oyaw)

    def map_pose(self, t):
        m = self.series['map_odom']
        if not len(m):
            return None
        i = max(0, np.searchsorted(m[:, 0], t) - 1)
        mx, my, mh = m[i, 2:5]
        x, y, h = self.pose(t)
        c, s = math.cos(mh), math.sin(mh)
        return mx + c * x - s * y, my + s * x + c * y, mh + h

    def _tilt(self, tau):
        imu = self.series['imu']
        imu = imu[np.argsort(imu[:, 0])]
        t = imu[:, 0]
        # 평지 정지 기준: 처음으로 3 s 이상 속도·각속도가 0 인 구간의 평균 가속도
        still = (np.abs(np.interp(t, self.ot, self.ov)) < 0.005) & (np.abs(np.interp(t, self.ot, self.ow)) < 0.01)
        start = None
        for i, flag in enumerate(still):
            if not flag:
                start = None
            elif start is None:
                start = i
            elif t[i] - t[start] >= 3.0:
                break
        else:
            raise ValueError('정지 구간이 없어 IMU 기준을 잡을 수 없음')
        a = imu[start:i + 1, 2:5].mean(0)
        self.level = a / np.linalg.norm(a)
        self.level_window = (float(t[start]), float(t[i]))
        est = UpEstimator(tau=tau)
        ups = np.empty((len(imu), 3))
        for j, row in enumerate(imu):
            ups[j] = est.update(row[0], row[2:5], row[5:8])
        self.it, self.ups = t, ups

    def up(self, t):
        u = np.array([np.interp(t, self.it, self.ups[:, i]) for i in range(3)])
        return u / np.linalg.norm(u)

    def tilt_deg(self, t):
        """(앞숙임 +, 좌우 +) [deg]. 평지 정지 기준 대비. u 의 x 성분이 줄면(뒤로 쏠림) 앞이 숙은 것."""
        u = np.stack([np.interp(t, self.it, self.ups[:, i]) for i in range(3)], -1)
        d = u - self.level
        return -np.degrees(np.arcsin(np.clip(d[..., 0], -1, 1))), np.degrees(np.arcsin(np.clip(d[..., 1], -1, 1)))

    def points(self, i, level=True, stride=2, max_depth=3.5, lag=0.0):
        """i 번째 깊이 장의 점(N×3, base_footprint). level=True 면 IMU 중력 보정. lag: IMU 를 읽는 시각 보정[s]."""
        z = self.depth[i, ::stride, ::stride].astype(np.float32) * 0.001
        ok = (z > 0.2) & (z < max_depth)
        p = self.rays[::stride, ::stride][ok] * z[ok, None] + self.cam_t
        if level:
            p = p @ rotation_between(self.up(self.frames_t[i] + lag), self.level).T
        return p


def near_plane(p, x=(0.45, 1.0), half=0.35, band=0.08, tol=0.010, iters=120, seed=0):
    """로봇 앞 가까운 바닥에 z = a·x + b·y + c 를 RANSAC 으로 맞춘다. 반환 (계수, 인라이어 비율, 점 수) 또는 None.

    RANSAC: 세 점으로 평면을 만들고 tol 안의 점이 가장 많은 것을 고른 뒤, 그 점들로 최소제곱 다시 맞춤.
    장애물이 섞여도 바닥이 다수이면 바닥을 고른다. 반대로 넓은 낮은 상자가 다수이면 상자 윗면을 바닥으로 잘못 고를 수 있다.
    """
    q = p[(p[:, 0] > x[0]) & (p[:, 0] < x[1]) & (np.abs(p[:, 1]) < half) & (np.abs(p[:, 2]) < band)]
    if len(q) < 200:
        return None
    rng = np.random.default_rng(seed)
    A = np.c_[q[:, 0], q[:, 1], np.ones(len(q))]
    sample = A[::max(1, len(q) // 1500)], q[::max(1, len(q) // 1500), 2]
    best, best_n = None, -1
    for _ in range(iters):
        j = rng.choice(len(q), 3, replace=False)
        try:
            c = np.linalg.solve(A[j], q[j, 2])
        except np.linalg.LinAlgError:
            continue
        if abs(c[0]) > 0.15 or abs(c[1]) > 0.15:
            continue
        n = int((np.abs(sample[0] @ c - sample[1]) < tol).sum())
        if n > best_n:
            best, best_n = c, n
    if best is None:
        return None
    for _ in range(2):
        inl = np.abs(A @ best - q[:, 2]) < tol
        if inl.sum() < 100:
            return None
        best = np.linalg.lstsq(A[inl], q[inl, 2], rcond=None)[0]
    return best, float(inl.mean()), len(q)
