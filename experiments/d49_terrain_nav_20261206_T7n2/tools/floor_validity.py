#!/usr/bin/env python3
"""[d49 A1/A4] 평평한 바닥이어야 할 화소가 거리별로 깊이값을 돌려주는 비율(관측 한계).

방법: 각 화소 광선을 z=0 평면(TF 장착값)과 교차시켜 '바닥이라면 보였을 거리'를 구한다. 화면 중앙 폭(|y|<0.35 m)에서
  floor   : 깊이가 있고 그 점 높이가 ±3 cm            (바닥을 실제로 봤다)
  above   : 깊이가 있고 점이 3 cm 보다 위             (바닥 앞의 물체)
  below   : 깊이가 있고 3 cm 보다 아래               (낙하·반사·오차)
  invalid : 깊이 0                                   (측정 없음 — 자유 공간의 증거가 아니다)
넓은 공간에서 움직인 수동 주행 전체를 합산하므로 장면 편향이 줄지만, 바닥 재질·조명 한 곳의 값이다.

사용: floor_validity.py <west2|manual9> <출력 json(새)> [장 간격]
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'terrain'))
import data as D  # noqa: E402

BINS = [0.45, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 2.0, 2.5, 3.0]


def main(name, out, every='5'):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    rec = D.Recording(name)
    r = rec.rays
    down = r[..., 2] < -1e-3
    k = np.where(down, -rec.cam_t[2] / np.where(down, r[..., 2], -1), 0)     # 광선 매개변수(=깊이)
    ground = r * k[..., None] + rec.cam_t
    sel = down & (np.abs(ground[..., 1]) < 0.35) & (ground[..., 0] >= BINS[0]) & (ground[..., 0] < BINS[-1])
    which = np.digitize(ground[..., 0][sel], BINS) - 1
    counts = np.zeros((len(BINS) - 1, 4))
    for i in range(0, len(rec.frames_t), int(every)):
        z = rec.depth[i].astype(np.float32)[sel] * 0.001
        h = z * r[..., 2][sel] + rec.cam_t[2]
        cls = np.where(z <= 0.2, 3, np.where(np.abs(h) <= 0.03, 0, np.where(h > 0.03, 1, 2)))
        np.add.at(counts, (which, cls), 1)
    table = [{'floor_distance_m': [BINS[i], BINS[i + 1]], **{n: round(100 * counts[i, j] / counts[i].sum(), 1)
              for j, n in enumerate(('floor_pct', 'above_pct', 'below_pct', 'invalid_pct'))}} for i in range(len(BINS) - 1)]
    Path(out).write_text(json.dumps({'recording': name, 'frames': len(range(0, len(rec.frames_t), int(every))), 'table': table}, indent=1))
    for row in table:
        print(row)


if __name__ == '__main__':
    main(*sys.argv[1:])
