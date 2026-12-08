#!/usr/bin/env python3
"""[d49 A3] 지면 분할 후보 비교: (1) 실제로 지나간 통로의 오차단 (2) 실차 장면에 합성한 위험의 검출.

장면 선택(참값의 근거): 그 시각부터 로봇이 12 s 안에 지금 방향으로 1.3 m 이상, 옆 이탈 0.10 m 이내로 직진했고
그동안 기울기 1.5° 이하였던 장면. 즉 앞 통로(x 0.45~1.3, |y|<0.15)는 '로봇이 실제로 밟고 지나간 평지'다.
따라서 이 통로에 HAZARD 가 생기면 오차단이다(사람 등 움직이는 것이 들어온 장면은 구별하지 못한다).

사용: eval_methods.py <출력 json(새)> <장면 수/기록> <west2> [manual9]
"""
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'terrain'))
sys.path.insert(0, str(HERE.parent / 'd20_terrain_trav_20261201_C6t1/terrain'))
import analyze as d20  # noqa: E402
import data as D  # noqa: E402
import inject as J  # noqa: E402
import methods as M  # noqa: E402
from geometry import Camera  # noqa: E402

SCENES = ['box2', 'box3', 'box5', 'cable5', 'cable10', 'sill24', 'stepup24', 'ramp7', 'drop5', 'drop15']
DIST = [0.6, 0.9, 1.2]
CORR_X, CORR_Y = (0.45, 1.30), 0.15
NAMES = ['fixed', 'fixed_imu', 'near_plane', 'line', 'cell_step', 'd20_r3']


def traversed(rec, i):
    t = rec.frames_t[i]
    ts = t + np.arange(0, 12.0, 0.1)
    if ts[-1] > rec.ot[-1]:
        return False
    x, y, h = rec.pose(ts)
    fwd = (x - x[0]) * np.cos(h[0]) + (y - y[0]) * np.sin(h[0])
    lat = -(x - x[0]) * np.sin(h[0]) + (y - y[0]) * np.cos(h[0])
    reach = np.argmax(fwd >= 1.3)
    if fwd[reach] < 1.3 or np.abs(lat[:reach + 1]).max() > 0.10:
        return False
    span = (rec.it >= t) & (rec.it <= ts[reach])
    return np.hypot(*rec.tilt_deg(rec.it[span])).max() < 1.5


def run(rec, z, name):
    """깊이(m, 200×320) → 격자 판정."""
    ok = (z > 0.2) & (z < 3.0)
    p = rec.rays[ok] * z[ok, None] + rec.cam_t
    if name == 'fixed':
        return M.fixed(p)
    if name == 'd20_r3':
        cam = Camera(width=320, height=200, fx=rec.fx / 2, fy=rec.fy / 2, cx=rec.cx / 2, cy=rec.cy / 2,
                     rotation=rec.cam_R, translation=rec.cam_t)
        res = d20.analyze(np.where(z > 0, z, np.nan), cam, d20.Params(stride=1, x_min=0.40, x_max=1.80), up=rec.up_i)
        cost = res['cost']
        nx, ny = cost.shape
        g = np.where(cost == 100, M.HAZARD, np.where(cost == 0, M.GROUND, M.UNKNOWN))
        out = np.zeros((M.NX, M.NY), int)
        out[:min(nx, M.NX), :min(ny, M.NY)] = g[:M.NX, :M.NY]
        return out
    q = p @ rec.R_i.T
    if name == 'fixed_imu':
        return M.fixed(q)
    if name == 'near_plane':
        return M.near_plane(q, D.near_plane(q[::4]))
    return M.line(q) if name == 'line' else M.cell_step(q)


def region(grid, x, ymax):
    i0, i1 = int((x[0] - M.X0) / M.CELL), int(np.ceil((x[1] - M.X0) / M.CELL - 1e-9))
    j0, j1 = int((M.Y1 - ymax) / M.CELL), int(np.ceil((M.Y1 + ymax) / M.CELL - 1e-9))
    return grid[max(i0, 0):min(i1, M.NX), j0:j1]


def main(out, count, *names):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    result = {'scenes': SCENES, 'distances': DIST, 'recordings': {}}
    for rn in names:
        rec = D.Recording(rn)
        pool = [i for i in range(0, len(rec.frames_t), 4) if traversed(rec, i)]
        step = max(1, len(pool) // int(count))
        frames = pool[::step][:int(count)]
        clean = {n: {'frames_with_false_block': 0, 'hazard_cells': 0, 'unknown_cells': 0, 'ground_cells': 0, 'ms': []} for n in NAMES}
        det = {}
        for i in frames:
            rec.up_i = rec.up(rec.frames_t[i])
            rec.R_i = D.rotation_between(rec.up_i, rec.level)
            z = rec.depth[i].astype(np.float32) * 0.001
            base = {}
            for n in NAMES:
                t0 = time.perf_counter()
                g = run(rec, z, n)
                clean[n]['ms'].append(1000 * (time.perf_counter() - t0))
                base[n] = g
                c = region(g, CORR_X, CORR_Y)
                clean[n]['frames_with_false_block'] += int((c == M.HAZARD).any())
                for key, v in (('hazard_cells', M.HAZARD), ('unknown_cells', M.UNKNOWN), ('ground_cells', M.GROUND)):
                    clean[n][key] += int((c == v).sum())
            for kind in SCENES:
                for dist in DIST:
                    for mode in ('optimistic', 'pessimistic'):
                        zz, changed, span = J.inject(z, rec.rays, rec.cam_t, kind, dist, mode)
                        for n in NAMES:
                            # 원본 장면에서 이미 위험이던 칸은 검출로 치지 않는다(합성이 새로 만든 칸만).
                            if (region(base[n], span, 0.15) == M.HAZARD).any():
                                continue
                            c = region(run(rec, zz, n), span, 0.15)
                            s = det.setdefault(f'{kind}@{dist}/{mode}/{n}', [0, 0, 0, 0])
                            s[0] += 1                                     # 평가 장면
                            s[1] += int((c == M.HAZARD).any())            # 위험으로 검출
                            s[2] += int((c == M.GROUND).mean() > 0.5)     # 구간의 과반을 지면 확인(= 위험 통과 쪽)
                            s[3] += int(changed.sum())
        for n, v in clean.items():
            cells = v['hazard_cells'] + v['unknown_cells'] + v['ground_cells']
            ms = np.array(v.pop('ms'))
            v.update(frames=len(frames), false_block_frame_pct=round(100 * v.pop('frames_with_false_block') / len(frames), 1),
                     hazard_cell_pct=round(100 * v['hazard_cells'] / cells, 2), unknown_cell_pct=round(100 * v['unknown_cells'] / cells, 1),
                     ms_median=round(float(np.median(ms)), 2), ms_p95=round(float(np.percentile(ms, 95)), 2))
        result['recordings'][rn] = {'eligible_frames': len(pool), 'frames': [int(f) for f in frames], 'clean_corridor': clean, 'injected': det}
        print('==', rn, 'eligible', len(pool), 'used', len(frames))
        for n, v in clean.items():
            print(f"  {n:11s} false_block {v['false_block_frame_pct']:5.1f}%  unknown {v['unknown_cell_pct']:5.1f}%  {v['ms_median']:6.1f} ms (p95 {v['ms_p95']})")
    Path(out).write_text(json.dumps(result, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:])
