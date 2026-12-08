#!/usr/bin/env python3
"""[d52] 정렬 안 한 깊이를 컬러 화면에 소프트웨어로 옮겨 보고, 정렬 과정에서 화면 밖으로 빠지는 관측을 센다.

학습 메모
  * 하드웨어 정렬(D2C)은 깊이 화소를 컬러 카메라 시점의 화면에 다시 놓는다. 컬러 화면(여기서는 640x400, 위 400행)
    밖으로 가는 화소는 사라진다. 같은 일을 기록에서 계산으로 흉내 낸다: 깊이 광학 → camera_link → 컬러 광학 → 투영.
  * 입력: 11-27 정렬 안 한 깊이 정지 기록(평지), 같은 기록의 /tf_static 외부 파라미터. 컬러 내부 파라미터는
    12-05 정렬 깊이의 camera_info(454.83, 330.6, 242.05)를 가정한다. 렌즈 왜곡·장치 내부 보정은 모형에 없다.
  * 장치의 실제 정렬 결과가 아니다. 같은 장면의 켬/끔 비교 기록이 있어야 확정된다.
  * 사용: source /opt/ros/humble/setup.bash && /usr/bin/python3 -B register_loss.py <새 결과.json>
"""
import glob
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]

OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)          # 광학 좌표 → 같은 위치의 일반 좌표
COLOR_T = np.array([-0.00062, 0.02993, 0.00026])                     # camera_link → camera_color_frame (11-27 /tf_static)
COLOR_Q = (-0.00422, -0.00618, -0.00195, 0.99997)
COLOR_K = (454.83, 454.83, 330.6, 242.05)                            # fx, fy, cx, cy (12-05 정렬 camera_info)


def quat_matrix(q):
    x, y, z, w = np.array(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def to_color_pixels(points_depth_optical, t=COLOR_T, q=COLOR_Q, k=COLOR_K):
    """깊이 광학 좌표의 점(N,3) → 컬러 화면 좌표(u, v)와 컬러 광학 깊이."""
    link = points_depth_optical @ OPT.T                               # camera_depth_frame 은 camera_link 와 같다
    colour = (link - t) @ quat_matrix(q)                              # 행벡터에 R 을 곱하면 R^T 를 적용한 것
    c = colour @ OPT                                                  # 일반 좌표 → 광학 좌표
    fx, fy, cx, cy = k
    return fx * c[:, 0] / c[:, 2] + cx, fy * c[:, 1] / c[:, 2] + cy, c[:, 2]


def classify(u, v):
    column_out = (u < -0.5) | (u >= 639.5)
    return {'inside_640x400': ~column_out & (v >= -0.5) & (v < 399.5),
            'below_400_inside_480': ~column_out & (v >= 399.5) & (v < 479.5),
            'below_480': ~column_out & (v >= 479.5),
            'above_top': ~column_out & (v < -0.5),
            'outside_columns': column_out}


def main(out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    sys.path.insert(0, str(ROOT / 'experiments/d50_terrain_followup_20261206_F3q8/tools'))
    import thin_eval as H
    result = {'assumption_color_k': COLOR_K, 'recordings': {}}
    for pattern in H.FLAT_STATIC:
        bag = glob.glob(str(ROOT / 'local_data' / pattern))[0]
        rec = H.StaticRecording(bag)
        v, u = np.mgrid[0:200, 0:320] * 2
        optical = np.stack([(u - 318.81) / 476.46, (v - 196.4) / 476.46, np.ones(u.shape)], -1)
        z = np.median(rec.depth[rec.pick].astype(float), axis=0) * 0.001
        ok = z > 0.15
        body = rec.rays[ok] * z[ok, None] + rec.cam_t                 # 장면 바닥에 맞춘 수평 좌표
        cu, cv, _ = to_color_pixels(optical[ok] * z[ok, None])
        floor = (np.abs(body[:, 2]) < 0.02) & (np.abs(body[:, 1]) < 0.18) & (body[:, 0] < 1.2)
        parts = classify(cu, cv)
        row = {'valid_pixels': int(ok.sum()), 'floor_pixels_in_lane': int(floor.sum()),
               'share_pct_all': {n: round(float(m.mean()) * 100, 1) for n, m in parts.items()},
               'share_pct_floor': {n: round(float(m[floor].mean()) * 100, 1) for n, m in parts.items()},
               'nearest_floor_x_m_p1': {}}
        for name, mask in (('raw', np.ones(len(body), bool)), ('registered_640x400', parts['inside_640x400']),
                           ('registered_640x480', parts['inside_640x400'] | parts['below_400_inside_480'])):
            pick = floor & mask
            row['nearest_floor_x_m_p1'][name] = round(float(np.percentile(body[pick, 0], 1)), 3) if pick.sum() > 50 else None
        full = optical[ok] * z[ok, None]
        big = np.tile(full, (4, 1))                                    # 전체 해상도 화소 수에 해당하는 계산량
        start = time.perf_counter()
        for _ in range(20):
            a, b, depth = to_color_pixels(big)
            inside = classify(a, b)['inside_640x400']
            image = np.full((400, 640), np.inf)
            np.minimum.at(image, (np.rint(b[inside]).astype(int), np.rint(a[inside]).astype(int)), depth[inside])
        row['laptop_numpy_register_ms_per_frame'] = round((time.perf_counter() - start) / 20 * 1000, 1)
        result['recordings'][pattern.split('/')[2]] = row
    with open(out, 'x') as f:
        json.dump(result, f, indent=1)
    print(json.dumps(result, indent=1))


if __name__ == '__main__':
    main(sys.argv[1])
