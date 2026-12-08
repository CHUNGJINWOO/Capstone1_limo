"""[d44] 공식 notebooks/offroad_open_loop.ipynb의 계산을 그대로 스크립트로 실행한다(공식 예제 재현).

데이터: TartanDrive 2의 공개 기록 turnpike_warehouse_2023-09-13-19-03-05 (CC BY 4.0, theairlab.org/TartanDrive2).
의미: offroad 모드의 8점은 0.5 s 간격의 미래 자세라서 실제 주행 자취와 점별로 비교할 수 있다(ADE/FDE).
      이것은 오프로드 차량 기록의 open-loop 비교이며 LIMO 실내 성능과 무관하다.
노트북과 다른 점: attention=sdpa(FlashAttention 미설치), 계측 추가, 그림을 파일로 저장.

사용: EDGE_ROBOTICS_DATA=<폴더> python official_offroad.py <출력.json> <출력.png> [cuda|cpu]
"""
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import torch
from PIL import Image, ImageDraw

from alpamayo2_edge_robotics.future_poses import future_poses
from alpamayo2_edge_robotics.policy import WaypointPolicy
from alpamayo2_edge_robotics.prompt import point_goal
from alpamayo2_edge_robotics.tartandrive2 import TartanDrive2Recording, download_recording

MOMENTS, SEEDS, EMBODIMENT = 6, [0], 'offroad'
out_json, out_png = sys.argv[1], sys.argv[2]
device = sys.argv[3] if len(sys.argv) > 3 else 'cuda'
if Path(out_json).exists():
    sys.exit('출력이 이미 있음: 덮어쓰지 않는다')
recording = TartanDrive2Recording(download_recording())
t = time.monotonic()
policy = WaypointPolicy(os.environ['EDGE_ROBOTICS_MODEL'], device=device, attn_implementation='sdpa')
load_s = time.monotonic() - t

horizon = policy.config.action_horizon
interval_s = policy.config.action_interval_s[policy.config.embodiment_id(EMBODIMENT)]
odometry = recording.world_odometry
run = max(range(len(recording.runs)), key=lambda index: len(recording.runs[index]))
kept_times_s = recording.frame_times_s[recording.runs[run]]
usable = np.flatnonzero(kept_times_s <= kept_times_s[-1] - horizon * interval_s)
positions = np.linspace(0, len(usable) - 1, MOMENTS + 2)[1:-1].astype(int)
observations = [recording.observation(int(index), run=run) for index in usable[positions]]

rows, tiles = [], []
for k, ob in enumerate(observations):
    frames = [recording.frame(number) for number in ob.frame_numbers]
    if device == 'cuda':
        torch.cuda.reset_peak_memory_stats()
    t = time.monotonic()
    predicted = policy.predict(goal=point_goal(*ob.goal_m), frames=frames, frame_indices=ob.frame_indices,
                               embodiment=EMBODIMENT, image_time_s=ob.image_time_s, world_odometry=odometry, seed=SEEDS[0])
    dt = time.monotonic() - t
    driven = future_poses(ob.image_time_s, odometry, horizon, interval_s)
    err = np.linalg.norm(predicted[:, :2] - driven[:, :2], axis=-1)
    rows.append({'moment': k, 'goal_m': [round(float(v), 3) for v in ob.goal_m], 'n_frames': len(frames),
                 'predicted': np.round(predicted, 4).tolist(), 'driven': np.round(driven, 4).tolist(),
                 'ade_m': round(float(err.mean()), 3), 'fde_m': round(float(err[-1]), 3), 'total_s': round(dt, 3),
                 'peak_alloc_gib': round(torch.cuda.max_memory_allocated() / 2**30, 3) if device == 'cuda' else None})
    # 타일: 왼쪽 카메라, 오른쪽 평면도(가로축 왼쪽+)
    tile = Image.new('RGB', (960, 320), 'white')
    cam = Image.fromarray(frames[-1]); cam.thumbnail((600, 320)); tile.paste(cam, (0, 0))
    d = ImageDraw.Draw(tile)
    reach = max(1.0, float(np.abs(np.concatenate([predicted[:, :2], driven[:, :2]])).max()))
    px = lambda f, left: (780 - left / reach * 150, 290 - f / reach * 260)
    for path, color in ((driven, (40, 40, 40)), (predicted, (235, 104, 52))):
        pts = [px(0, 0)] + [px(p[0], p[1]) for p in path]
        d.line(pts, fill=color, width=3)
        for p in pts:
            d.ellipse([p[0] - 3, p[1] - 3, p[0] + 3, p[1] + 3], fill=color)
    d.text((605, 8), f'driven=black  predicted=orange\nADE {err.mean():.2f} m  FDE(4 s) {err[-1]:.2f} m\nscale: {reach:.1f} m', fill=(0, 0, 0))
    tiles.append(tile)

result = {'notebook': 'offroad_open_loop', 'device': device, 'load_s': round(load_s, 2), 'seed': SEEDS[0], 'moments': rows,
          'ade_mean_m': round(float(np.mean([r['ade_m'] for r in rows])), 3),
          'fde_mean_m': round(float(np.mean([r['fde_m'] for r in rows])), 3)}
Path(out_json).write_text(json.dumps(result, indent=1))
sheet = Image.new('RGB', (1920, 960 + 30), 'white')
for i, tile in enumerate(tiles):
    sheet.paste(tile, ((i % 2) * 960, 30 + (i // 2) * 320))
ImageDraw.Draw(sheet).text((10, 8), 'Official offroad open-loop example (offline). Data: TartanDrive 2, CC BY 4.0. Model: Alpamayo 2 Edge for Robotics, SDPA.', fill=(0, 0, 0))
sheet.save(out_png)
print(json.dumps({k: result[k] for k in ('ade_mean_m', 'fde_mean_m', 'load_s')}), [r['total_s'] for r in rows])
