"""[Claude-05 12-02] 낙하 위험(바닥이 없음) 판정의 계산부. 선택 기능, 실차 미적용.

[학습] 바닥은 base_footprint의 z=0 평면이라고 가정한다. 픽셀 광선이 그 평면과 만나는 곳(예상 바닥 위치)을 미리 계산해 로봇 앞의
감시 구역을 칸으로 나눈다. 매 장마다 칸 안의 픽셀을 **실측 높이**로 분류한다.
  바닥 |h| ≤ floor_band · 아래 h < -drop_depth(바닥 평면을 지나 더 낮은 곳에 닿음) · 위 h > floor_band(장애물)
  모호(-drop_depth ≤ h < -floor_band) · 무효(0·NaN·inf·너무 가까움)
칸 판정: 아래 비율 ≥ drop_fraction → DROP. 아니면 (바닥+위) 비율 < known_fraction → UNKNOWN. 그 밖은 OK.
무효·모호는 '안전한 바닥'으로 세지 않는다. 공개 구현 depth_nav_tools/cliff_detector는 0·NaN 픽셀을 건너뛰어(판정에서 제외)
이 요구와 다르다. 카메라 모델·장착 자세·영상 변환은 light_depth.core(기존 Depth 필터)를 그대로 쓴다."""
import math

import numpy as np

from light_depth.core import Projector, Settings

OK, DROP, UNKNOWN = 'OK', 'DROP', 'UNKNOWN'


# x_far 0.80: 현장 기록 한 장면(20261130_field_210910)에서 0.9 m 너머 바닥의 무효 화소가 많아(칸 최소 확인 비율 중앙 0.44)
# 1.10 m 구역은 정상 바닥도 계속 UNKNOWN이었다. 한 장면으로 정한 값이라 다른 바닥에서 다시 확인해야 한다.
class CliffSettings:
    def __init__(self, x_near=0.62, x_far=0.80, half_width=0.20, x_cells=1, y_cells=3, floor_band=0.03, drop_depth=0.05,
                 drop_fraction=0.20, known_fraction=0.70, min_range=0.20, stride=4, min_cell_pixels=20):
        self.__dict__.update({k: v for k, v in locals().items() if k != 'self'})
        values = [x_near, x_far, half_width, floor_band, drop_depth, drop_fraction, known_fraction, min_range]
        if not all(math.isfinite(v) for v in values) or not (0 < x_near < x_far) or half_width <= 0 \
                or not (0 < floor_band <= drop_depth) or not (0 < drop_fraction <= 1) or not (0 < known_fraction <= 1) \
                or min_range < 0 or min(int(x_cells), int(y_cells), int(stride), int(min_cell_pixels)) < 1:
            raise ValueError('INVALID_CLIFF_SETTINGS')


class CliffChecker:
    def __init__(self, k, width, height, transform, s):
        p = Projector(k, width, height, transform, Settings(stride=s.stride, min_range=s.min_range))
        ray_z, off_z = p.body[:, 2], float(p.offset[2])
        if off_z <= 0:
            raise ValueError('CAMERA_NOT_ABOVE_FLOOR')
        with np.errstate(divide='ignore', invalid='ignore'):
            reach = np.where(ray_z < -1e-6, -off_z / ray_z, np.inf)  # 바닥 평면까지의 z-깊이
        x = p.offset[0] + reach * p.body[:, 0]
        y = p.offset[1] + reach * p.body[:, 1]
        with np.errstate(invalid='ignore'):
            inside = np.isfinite(reach) & (x >= s.x_near) & (x < s.x_far) & (np.abs(y) <= s.half_width) & (reach * p.norm >= s.min_range)
        self.index = np.flatnonzero(inside)
        ix = np.minimum(((x[self.index] - s.x_near) / (s.x_far - s.x_near) * s.x_cells).astype(int), s.x_cells - 1)
        iy = np.minimum(((y[self.index] + s.half_width) / (2 * s.half_width) * s.y_cells).astype(int), s.y_cells - 1)
        self.cell = ix * s.y_cells + iy
        self.count = np.bincount(self.cell, minlength=s.x_cells * s.y_cells)
        if self.count.min() < s.min_cell_pixels:  # 감시 구역의 일부가 화면에 안 보이면 시작하지 않는다
            raise ValueError('ROI_NOT_VISIBLE:min_pixels=%d' % self.count.min())
        self.ray_z, self.norm = ray_z[self.index], p.norm[self.index]
        self.off_z, self.shape, self.s = off_z, (height, width), s

    def evaluate(self, depth_m):
        """depth_m: (H, W) 미터. 반환 {state, drop_cells, unknown_cells, fractions}."""
        s = self.s
        if depth_m.shape != self.shape:
            raise ValueError('IMAGE_SIZE_CHANGED')
        z = depth_m[::s.stride, ::s.stride].reshape(-1)[self.index]
        with np.errstate(invalid='ignore'):
            valid = np.isfinite(z) & (z > 0) & (z * self.norm >= s.min_range)
            h = np.where(valid, z, 0) * self.ray_z + self.off_z
        n = len(self.count)
        share = lambda mask: np.bincount(self.cell[mask], minlength=n) / self.count
        floor = share(valid & (np.abs(h) <= s.floor_band))
        below = share(valid & (h < -s.drop_depth))
        above = share(valid & (h > s.floor_band))
        drop = below >= s.drop_fraction
        unknown = ~drop & (floor + above < s.known_fraction)
        state = DROP if drop.any() else UNKNOWN if unknown.any() else OK
        total = lambda a: round(float((a * self.count).sum() / self.count.sum()), 3)
        return {'state': state, 'drop_cells': int(drop.sum()), 'unknown_cells': int(unknown.sum()), 'cells': n,
                'floor': total(floor), 'below': total(below), 'above': total(above), 'invalid': total(share(~valid))}
