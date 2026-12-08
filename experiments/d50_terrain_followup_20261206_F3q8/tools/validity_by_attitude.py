#!/usr/bin/env python3
"""[d50] 바닥이 있어야 할 화소의 무효 깊이 비율을 거리 × IMU 피치(평지 정지 대비)로 나눈다.

원리: 화소 광선 r(카메라→base)을 그때의 IMU 수평 보정으로 돌리면, 평평한 바닥 z=0 과 만나는 배율 s = -c_z / r_z 와
그 지점의 앞쪽 거리 x = c_x + s·r_x 를 알 수 있다(r_z<0 인 화소만). 실제 바닥이 거기 있다는 보장은 없고(물체·단차),
'바닥이라면 이 거리'라는 기하 분류다. 카메라 장착각은 고정이라 거리와 입사각은 이 기록으로 분리할 수 없다.

사용: /usr/bin/python3 -s -B tools/validity_by_attitude.py <출력 json(새)>
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'tools'))
import ground_state as G  # noqa: E402  (d49 모듈 경로 설정 포함)
import data as D  # noqa: E402

DIST = ((0.6, 0.8), (0.8, 1.0), (1.0, 1.2), (1.2, 1.4), (1.4, 1.6))
PITCH = ((-15, -1.0), (-1.0, -0.3), (-0.3, 0.3), (0.3, 1.0), (1.0, 15))


def main(out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    result = {'pitch_deg_sign': '앞 숙임 +', 'dist_m': DIST, 'pitch_bins': PITCH, 'recordings': {}}
    for name in ('west2', 'manual9', 'manual4'):
        rec = G.load(name)
        total = np.zeros((len(PITCH), len(DIST)))
        bad = np.zeros_like(total)
        frames = np.zeros(len(PITCH), int)
        for i in range(0, len(rec.frames_t), 3):
            t = rec.frames_t[i]
            pitch = float(rec.tilt_deg(t)[0])
            b = next((k for k, (lo, hi) in enumerate(PITCH) if lo <= pitch < hi), None)
            if b is None:
                continue
            frames[b] += 1
            R = D.rotation_between(rec.up(t), rec.level)
            rays, c = rec.rays @ R.T, R @ rec.cam_t
            down = rays[..., 2] < -0.02
            s = np.where(down, -c[2] / np.where(down, rays[..., 2], -1.0), 0.0)
            x, y = c[0] + s * rays[..., 0], c[1] + s * rays[..., 1]
            invalid = rec.depth[i] == 0
            for d, (lo, hi) in enumerate(DIST):
                m = down & (x >= lo) & (x < hi) & (np.abs(y) < 0.35)
                total[b, d] += m.sum()
                bad[b, d] += invalid[m].sum()
        table = [[None if total[b, d] < 1000 else round(float(100 * bad[b, d] / total[b, d]), 1) for d in range(len(DIST))] for b in range(len(PITCH))]
        result['recordings'][name] = {'frames_per_pitch_bin': frames.tolist(), 'invalid_pct': table}
        print(name, frames.tolist())
        for (lo, hi), row in zip(PITCH, table):
            print(f'  pitch {lo:>5}..{hi:<5}', row)
    Path(out).write_text(json.dumps(result, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main(sys.argv[1])
