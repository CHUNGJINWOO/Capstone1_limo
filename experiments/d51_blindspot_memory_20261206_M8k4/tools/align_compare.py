#!/usr/bin/env python3
"""[d51] 깊이 정렬(depth_align) 여부에 따른 화면 아랫변과 가장 가까운 보이는 바닥 비교.

학습 메모
  * 정렬 깊이(12-05): camera_color_optical_frame, fy 454.8, cy 242.1 — 400행 영상의 중심이 아래쪽 242 에 있다
    (480행 컬러의 위 400행을 쓰는 형태로 보인다). 정렬 안 한 깊이(11-27): camera_depth_optical_frame, fy 476.5, cy 196.4.
  * 두 기록은 날짜·장소가 다르다. 11-27 은 TF 에 카메라 높이가 비어 있어 그 장면의 바닥에 평면을 맞춘다.
  * 기하 값은 camera_info 에서, '실제로 깊이가 나오는가'는 아랫줄 유효 비율로 확인한다.
  * 사용: source /opt/ros/humble/setup.bash && /usr/bin/python3 -B align_compare.py <새 결과.json>
"""
import glob
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'experiments/d50_terrain_followup_20261206_F3q8/tools'))
import thin_eval as H  # noqa: E402

ALIGNED = {'fy': 454.83, 'cy': 242.05, 'optical_down_deg': 1.81, 'cam_x': 0.0834, 'cam_h': 0.1923}


def predict(fy, cy, pitch_deg, cam_x, cam_h, row=399):
    down = math.degrees(math.atan((row - cy) / fy)) + pitch_deg
    slope = math.tan(math.radians(down))
    return {'bottom_edge_down_deg': round(down, 2), 'nearest_floor_x_m': round(cam_x + cam_h / slope, 3),
            'min_visible_height_mm': {x: round(max(0.0, cam_h - slope * (float(x) - cam_x)) * 1000, 1) for x in ('0.30', '0.35', '0.40', '0.45', '0.50')},
            'x_leaves_view_m': {h: round(cam_x + (cam_h - int(h) / 1000) / slope, 3) for h in ('25', '30', '50', '80')}}


def main(out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    result = {'aligned_1205': predict(ALIGNED['fy'], ALIGNED['cy'], ALIGNED['optical_down_deg'], ALIGNED['cam_x'], ALIGNED['cam_h']),
              # 정렬 안 한 깊이를 12-05 장착값(camera_link 아래 2.52°, 높이 0.192)에 얹은 계산
              'unaligned_on_same_mount': predict(476.5, 196.4, 2.52, ALIGNED['cam_x'], ALIGNED['cam_h']), 'static_1127': {}}
    for pattern in H.FLAT_STATIC:
        bag = glob.glob(str(ROOT / 'local_data' / pattern))[0]
        rec = H.StaticRecording(bag)
        z = np.asarray(rec.depth) / 1000.0
        n, h, w = z.shape
        mid = slice(w // 2 - 20, w // 2 + 20)
        ray = rec.rays[-1, w // 2]
        bottom = z[:, -1, :]
        ok = bottom[:, mid] > 0
        p = rec.rays[-1][None] * bottom[..., None] + rec.cam_t
        result['static_1127'][pattern.split('/')[2]] = {
            'frames': n, 'shape': [h, w], 'fitted_cam_height_m': round(float(rec.cam_t[2]), 4),
            'bottom_ray_down_deg': round(float(np.degrees(np.arctan2(-ray[2], ray[0]))), 2),
            'bottom_row_valid_pct': round(float((bottom > 0).mean()) * 100, 1),
            'central_bottom_floor_x_m_median': round(float(np.median(p[:, mid, 0][ok])), 3) if ok.any() else None,
            'central_bottom_floor_z_mm_median': round(float(np.median(p[:, mid, 2][ok])) * 1000, 1) if ok.any() else None}
    with open(out, 'x') as f:
        json.dump(result, f, indent=1)
    print(json.dumps(result, indent=1))


if __name__ == '__main__':
    main(sys.argv[1])
