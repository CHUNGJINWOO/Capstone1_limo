#!/usr/bin/env python3
"""정지 실차 기록에서 여러 장의 화소별 중앙값이 확인 범위(FREE)를 얼마나 되살리는지. 사용(ROS source 뒤): python3 -s -B tools/real_temporal.py <run_id>

정지 상태 전용 확인이다. 이동 중에는 자세 보정 없이 겹치면 안 되며 그 처리는 구현하지 않았다. 장착값은 같은 기록의 바닥 맞춤(순환: 독립 검증 아님)."""
import json, math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain')); sys.path.insert(0, str(ROOT / 'tools'))
import analyze as A, calibrate_bag as CB, geometry as G      # noqa: E402
from run_real_bags import BAGS                               # noqa: E402
out = ROOT / 'runs' / sys.argv[1]; out.mkdir(exist_ok=False)
res = {}
for name in ('flat_1127_a', 'flat_1127_b', 'f5depth_1130', 'chair_wardrobe_1127'):
    cal = CB.run(BAGS[name])
    e = cal.get('estimate') or {'height_m': 0.19, 'pitch_down_deg': 0.0, 'roll_deg': 0.0}
    depths, info, tf, _, _ = CB.read_bag(BAGS[name], 100)
    x_cam = float(CB.chain(tf, 'camera_link', 'base_footprint')[0, 3])
    cam = G.Camera(info.width, info.height, info.k[0], info.k[4], info.k[2], info.k[5],
                   rotation=G.optical_to_base(math.radians(e['pitch_down_deg']), math.radians(e['roll_deg'])), translation=np.array([x_cam, 0.0, e['height_m']]))
    st = np.stack([np.frombuffer(bytes(i.data), np.uint16).reshape(i.height, i.width) * 1e-3 for i in depths])
    st = np.where(st > 0, st, np.inf)
    res[name] = {'mount': 'floor_fit' if cal.get('estimate') else 'nominal'}
    ys = A.cell_centers(A.Params())[1]; lane = np.abs(ys) <= 0.19
    for n in (1, 3, 7, 15):
        free, lethal, lane_free = [], [], []
        for s in range(0, len(st) - n + 1, max(n, 5)):
            w = np.sort(st[s:s + n], axis=0)
            c = np.isfinite(w).sum(0)
            med = np.take_along_axis(w, (np.maximum(c, 1) // 2)[None], 0)[0]
            d = np.where((c >= n // 2 + 1) & np.isfinite(med), med, np.nan)          # 과반이 유효한 화소만
            r = A.analyze(d, cam, A.Params(), up=np.array([0.0, 0.0, 1.0]))
            free.append(float((r['cost'] == A.FREE).mean())); lethal.append(float((r['cost'] == A.LETHAL).mean()))
            lane_free.append(float((r['cost'][:, lane] == A.FREE).mean()))
        res[name]['n%d' % n] = {'windows': len(free), 'free': round(float(np.median(free)), 4), 'lane_free': round(float(np.median(lane_free)), 4),
                                'lethal': round(float(np.median(lethal)), 4), 'lethal_max': round(float(max(lethal)), 4)}
    print(name, json.dumps(res[name]), flush=True)
(out / 'results.json').write_text(json.dumps(res, indent=1))
