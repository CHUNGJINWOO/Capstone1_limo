"""[Claude-05 12-02] depth image → 바닥보다 높은 장애물만(base_footprint) → 격자 다운샘플. ROS 없이 시험할 수 있는 계산부.

[학습] 점군을 만들지 않는다. 픽셀 (u,v)의 광선 방향을 몸체 좌표로 미리 돌려 두면, 점의 높이는 `깊이 × ray_z + 카메라 높이`라는
곱셈 한 번이다. 창(min_height~max_height)에 든 픽셀만 x, y를 계산한다. 판정 조건(거리·높이·자기 반경)은 기존 filtering.py와 같다.
- 장애물: 3 cm 격자 칸마다 점이 min_points개 이상이면 평균점 하나.
- 지우기(clearing): 방위각 칸마다 가장 먼 **바닥** 점 하나. 바닥이 보였다는 것은 그 방향이 비어 있다는 근거다."""
import math

import numpy as np

from .filtering import rotation


class Settings:
    def __init__(self, min_range=0.20, max_range=2.50, min_height=0.025, max_height=0.35, self_radius=0.19,
                 stride=2, voxel=0.03, min_points=3, floor_band=0.025, clear_bins=64,
                 clear_range_step=0.0, clear_height_step=0.0):
        self.__dict__.update({k: v for k, v in locals().items() if k != 'self'})
        values = [min_range, max_range, min_height, max_height, self_radius, voxel, floor_band, clear_range_step, clear_height_step]
        # 설정이 비유한·역순이면 '표시 없이 지우기만' 할 수 있으므로 시작에서 실패한다(fail-closed).
        if not all(math.isfinite(v) for v in values) or not (0 <= min_range < max_range) or not min_height < max_height \
                or self_radius < 0 or voxel <= 0 or floor_band <= 0 or int(stride) < 1 or int(min_points) < 1 \
                or int(clear_bins) < 1 or clear_range_step < 0 or clear_height_step < 0:
            raise ValueError('INVALID_DEPTH_SETTINGS')


class Projector:
    """내부 파라미터·해상도·카메라 장착 자세가 같으면 재사용한다. transform: geometry_msgs Transform(camera optical → base)."""

    def __init__(self, k, width, height, transform, s):
        fx, fy, cx, cy = float(k[0]), float(k[4]), float(k[2]), float(k[5])
        t = transform.translation
        offset = np.array([t.x, t.y, t.z], float)
        if not (math.isfinite(fx) and math.isfinite(fy) and fx > 0 and fy > 0 and math.isfinite(cx) and math.isfinite(cy)
                and np.isfinite(offset).all() and width > 0 and height > 0):
            raise ValueError('INVALID_CAMERA_MODEL')
        u, v = np.meshgrid(np.arange(0, width, s.stride), np.arange(0, height, s.stride))
        ray = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones(u.shape)], -1).reshape(-1, 3)
        self.norm = np.linalg.norm(ray, axis=1).astype(np.float32)
        self.body = (ray @ rotation(transform.rotation).T).astype(np.float32)
        self.offset = offset.astype(np.float32)
        # 방위각 칸 번호: 화면의 열 순서를 그대로 쓴다.
        self.column = ((u.reshape(-1) * s.clear_bins) // width).astype(np.int32)
        self.shape, self.s = (height, width), s

    def process(self, depth_m, tilt=None):
        """depth_m: (H, W) float32 미터(0·NaN·inf = 무효). 반환 (obstacles Nx3, clearing Mx3, counts)."""
        s = self.s
        if depth_m.shape != self.shape:
            raise ValueError('IMAGE_SIZE_CHANGED')
        z = depth_m[::s.stride, ::s.stride].reshape(-1)
        with np.errstate(invalid='ignore'):
            distance = z * self.norm
            valid = np.isfinite(z) & (z > 0) & (distance >= s.min_range) & (distance <= s.max_range)
        index = np.flatnonzero(valid)
        height = z[index] * self.body[index, 2] + self.offset[2]
        if tilt is not None:  # 중력 기준 높이로 보정(12-05 단차 대응). tilt=(du_x, du_y)
            height = height + tilt[0] * (z[index] * self.body[index, 0] + self.offset[0]) \
                            + tilt[1] * (z[index] * self.body[index, 1] + self.offset[1])
        high = index[(height >= s.min_height) & (height <= s.max_height)]
        floor = index[np.abs(height) < s.floor_band]
        points = self.body[high] * z[high, None] + self.offset
        points = level_z(points, tilt)
        points = points[np.hypot(points[:, 0], points[:, 1]) > s.self_radius]
        obstacles = voxel_mean(points, s.voxel, s.min_points)
        clearing = np.empty((0, 3), np.float32)
        if len(floor):
            ground = level_z(self.body[floor] * z[floor, None] + self.offset, tilt)
            far = np.hypot(ground[:, 0], ground[:, 1])
            group = self.column[floor].astype(np.int64)
            if s.clear_range_step > 0:  # 3D(Voxel) 지우기용: 방위 칸 × 거리 구간마다 끝점 하나(광선이 낮게 지나는 곳이 늘어난다)
                group = group * 1000 + np.floor(far / s.clear_range_step).astype(np.int64)
            order = np.lexsort((-far, group))
            _, first = np.unique(group[order], return_index=True)
            clearing = ground[order[first]]
        if s.clear_height_step > 0:  # 바닥 위로 보이는 면(뒤의 벽 등)까지의 광선: 그 사이 높은 칸이 비었다는 근거
            above = index[(height >= s.floor_band) & (height <= s.max_height)]
            if len(above):
                seen = level_z(self.body[above] * z[above, None] + self.offset, tilt)
                far = np.hypot(seen[:, 0], seen[:, 1])
                level = np.floor((seen[:, 2] - s.floor_band) / s.clear_height_step).astype(np.int64)
                group = self.column[above].astype(np.int64) * 1000 + level
                order = np.lexsort((-far, group))
                _, first = np.unique(group[order], return_index=True)
                clearing = np.concatenate([clearing, seen[order[first]]])
        counts = {'valid_points': int(len(index)), 'obstacle_points': int(len(points)), 'output_points': int(len(obstacles)),
                  'floor_points': int(len(floor))}
        return obstacles.astype(np.float32), clearing.astype(np.float32), counts


def level_z(points, tilt):
    """점의 z 를 중력 기준 높이로 바꾼다(x, y 는 작은 각도에서 거의 같아 그대로 둔다)."""
    if tilt is not None and len(points):
        points = points.copy()
        points[:, 2] += tilt[0] * points[:, 0] + tilt[1] * points[:, 1]
    return points


def voxel_mean(points, voxel, min_points):
    if not len(points):
        return np.empty((0, 3), np.float32)
    cell = np.floor(points / voxel).astype(np.int64) + 4096
    key = (cell[:, 0] << 32) | (cell[:, 1] << 16) | cell[:, 2]
    _, inverse, count = np.unique(key, return_inverse=True, return_counts=True)
    mean = np.stack([np.bincount(inverse, points[:, i]) for i in range(3)], 1) / count[:, None]
    return mean[count >= min_points].astype(np.float32)


def depth_to_metres(data, width, height, step, encoding, bigendian=False):
    """sensor_msgs/Image의 바이트를 (H, W) 미터 배열로. 16UC1(mm)·32FC1(m)만 받고 크기가 어긋나면 실패."""
    kinds = {'16UC1': (np.uint16, 0.001), '32FC1': (np.float32, 1.0)}
    if encoding not in kinds:
        raise ValueError('UNSUPPORTED_ENCODING:%s' % encoding)
    dtype, scale = kinds[encoding]
    item = np.dtype(dtype).itemsize
    if width <= 0 or height <= 0 or step < width * item or step % item or len(data) != step * height:
        raise ValueError('BAD_IMAGE_SIZE')
    raw = np.frombuffer(data, np.dtype(dtype).newbyteorder('>' if bigendian else '<')).reshape(height, step // item)
    return raw[:, :width].astype(np.float32) * np.float32(scale)
