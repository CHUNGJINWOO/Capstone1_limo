#!/usr/bin/env python3
"""[d50] 지면 관측 상태(직접 관측 / 보간 / 미관측 / 지면 아님)와 다중 프레임 누적의 한계. 연구 코드, 주행에 연결하지 않는다.

원리
  * '깊이 값이 없다'와 '바닥이 비어 있다'는 다르다. 그래서 칸마다 어떤 증거가 있었는지를 상태로 남긴다.
      DIRECT   : 그 칸에서 바닥 높이 대(|z| ≤ band)의 점이 min_pts 개 이상 실제로 측정됨
      INTERP   : 직접 점은 없지만, 진행 방향 앞뒤의 DIRECT 칸 사이 틈이 max_gap 이하이고 두 끝 높이가 비슷함.
                 지면을 '추정'했을 뿐이므로 빈 공간(FREE)으로 쓰지 않는다. 틈 안의 낙차·선은 볼 수 없다.
      OTHER    : band 밖(위 또는 아래)의 점이 있음 → 장애물·낙차 후보. 지면이 아니다.
      UNSEEN   : 위 어느 것도 아님
  * 좌표: 대상 시각의 base_footprint(x 앞, y 왼쪽, z 위). 과거 장면은 각 시각의 IMU 수평 보정 후 odom 상대 자세로 옮긴다.
    z' = z, [x', y'] = R(Δyaw)[x, y] + [Δx, Δy]. odom 오차와 움직인 물체는 누적의 한계로 남는다.
  * 카메라 사각: 영상 아래 끝 광선의 내려보는 각 θ = atan((H-1-cy)/fy) + 장착 피치 p. 바닥이 처음 보이는 거리는
    x = x_cam + h_cam / tan θ. 그보다 가까운 바닥은 '과거에 보았을 때만' 알 수 있고, 처음 켜서 정지해 있으면 영영 모른다.

사용: /usr/bin/python3 -s -B tools/ground_state.py <출력 json(새)>
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
D49 = HERE.parent / 'd49_terrain_nav_20261206_T7n2'
sys.path.insert(0, str(D49 / 'terrain'))
sys.path.insert(0, str(D49 / 'tools'))

UNSEEN, DIRECT, INTERP, OTHER = 0, 1, 2, 3
CELL, X1, Y1 = 0.05, 2.0, 0.25
NX, NY = int(round(X1 / CELL)), int(round(2 * Y1 / CELL))
TRACKS = (0.0875, -0.0875)
BINS = ((0.20, 0.40), (0.40, 0.55), (0.55, 0.80), (0.80, 1.00), (1.00, 1.20), (1.20, 1.50))


def counts(p, band=0.04):
    """점(N×3) → (바닥대 점 수, 바닥대 밖 점 수, 바닥대 z 합) 격자."""
    i = np.floor(p[:, 0] / CELL).astype(int)
    j = np.floor((p[:, 1] + Y1) / CELL).astype(int)
    ok = (i >= 0) & (i < NX) & (j >= 0) & (j < NY) & (p[:, 2] > -0.5) & (p[:, 2] < 0.30)
    k, z = i[ok] * NY + j[ok], p[ok, 2]
    floor = np.abs(z) <= band
    g = np.bincount(k[floor], minlength=NX * NY)
    o = np.bincount(k[~floor], minlength=NX * NY)
    s = np.bincount(k[floor], weights=z[floor], minlength=NX * NY)
    return g.reshape(NX, NY), o.reshape(NX, NY), s.reshape(NX, NY)


def states(g, o, s, min_pts=4, max_gap=0.15, max_dz=0.012):
    """격자 → 상태. 바닥대 밖 점이 min_pts 이상이면 OTHER 가 우선한다(보수적)."""
    st = np.full(g.shape, UNSEEN)
    st[g >= min_pts] = DIRECT
    st[o >= min_pts] = OTHER
    z = np.divide(s, np.maximum(g, 1))
    gap_cells = int(round(max_gap / CELL))
    for j in range(g.shape[1]):
        seen = np.flatnonzero(st[:, j] != UNSEEN)
        for a, b in zip(seen[:-1], seen[1:]):
            if 1 < b - a <= gap_cells + 1 and st[a, j] == DIRECT and st[b, j] == DIRECT and abs(z[a, j] - z[b, j]) <= max_dz:
                st[a + 1:b, j] = INTERP
    return st


def free_mask(st):
    """'지면을 직접 확인했다'고 쓸 수 있는 칸. INTERP·UNSEEN·OTHER 는 포함하지 않는다."""
    return st == DIRECT


def track_cells(st, x0, x1):
    ys = -Y1 + (np.arange(NY) + 0.5) * CELL
    cols = np.zeros(NY, bool)
    for side in TRACKS:
        cols |= np.abs(ys - side) <= 0.03
    return st[int(round(x0 / CELL)):int(round(x1 / CELL))][:, cols]


def continuous(st, start=0.20, allow=(DIRECT,)):
    """start 부터 두 바퀴 자국의 모든 칸이 allow 상태로 이어지는 거리의 끝 x. 첫 칸부터 아니면 start."""
    x = start
    while x + CELL <= X1 + 1e-9 and np.isin(track_cells(st, x, x + CELL), allow).all():
        x += CELL
    return round(x, 2)


def accumulate(rec, t, frames):
    import data as D
    x0, y0, h0 = rec.pose(t)
    total = [np.zeros((NX, NY)) for _ in range(3)]
    for i in frames:
        ti = rec.frames_t[i]
        x, y, h = rec.pose(ti)
        dx, dy = np.cos(h0) * (x - x0) + np.sin(h0) * (y - y0), -np.sin(h0) * (x - x0) + np.cos(h0) * (y - y0)
        dh = float(h - h0)
        z = rec.depth[i].astype(np.float32) * 0.001
        ok = (z > 0.2) & (z < 2.5)
        p = rec.rays[ok] * z[ok, None] + rec.cam_t
        p = p @ D.rotation_between(rec.up(ti), rec.level).T
        c, s = math.cos(dh), math.sin(dh)
        q = np.c_[dx + c * p[:, 0] - s * p[:, 1], dy + s * p[:, 0] + c * p[:, 1], p[:, 2]]
        for acc, new in zip(total, counts(q)):
            acc += new
    return total


def accumulate_checked(rec, t, frames, min_pts=4):
    """장면별로 판정 가능한(칸에 min_pts 이상) 증거만 누적한다."""
    g, o, s = (np.zeros((NX, NY)) for _ in range(3))
    for i in frames:
        gi, oi, si = accumulate(rec, t, [i])
        keep_g, keep_o = gi >= min_pts, oi >= min_pts
        g += gi * keep_g
        s += si * keep_g
        o += oi * keep_o
    return g, o, s


def blind_table(cam_x, cam_h, fy, cy, height):
    return [{'mount_pitch_down_deg': p,
             'nearest_floor_x_m': round(cam_x + cam_h / math.tan(math.atan((height - 1 - cy) / fy) + math.radians(p)), 3)}
            for p in (0.0, 2.5, 5.0, 10.0, 15.0)]


def load(name):
    import data as D
    if name == 'manual4':                     # d49 설정 조정에 쓰지 않은 세션(d50 에서 새로 추출)
        keep, D.BIG = D.BIG, D.ROOT / 'local_data/d50_terrain_followup_F3q8'
        try:
            return D.Recording(name)
        finally:
            D.BIG = keep
    return D.Recording(name)


def main(out):
    import eval_traversability as E
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    result = {'cell_m': CELL, 'history_s': E.PAST_S, 'history_step_s': E.STEP_S, 'bins': BINS, 'recordings': {}}
    for name in ('west2', 'manual9', 'manual4'):
        rec = load(name)
        if 'blind_zone' not in result:
            result['blind_zone'] = blind_table(float(rec.cam_t[0]), float(rec.cam_t[2]), rec.fy, rec.cy, 400)
        groups = {}
        t_all = np.arange(rec.frames_t[0] + E.PAST_S, rec.frames_t[-1], 2.0)
        for t in t_all:
            i = int(np.searchsorted(rec.frames_t, t, side='right') - 1)
            t = rec.frames_t[i]
            ts = np.arange(t - E.PAST_S, t, 0.1)
            x, y, _ = rec.pose(ts)
            travel = float(np.hypot(np.diff(x), np.diff(y)).sum())
            kind = 'moved>=0.3m' if travel >= 0.3 else ('still<0.05m' if travel < 0.05 else 'between')
            pitch = abs(float(rec.tilt_deg(t)[0]))
            single = states(*accumulate(rec, t, [i]))
            multi = states(*accumulate_checked(rec, t, E.history(rec, t)))
            for key in (kind, 'all'):
                grp = groups.setdefault(key, {'n': 0, 'single': np.zeros((len(BINS), 4)), 'multi': np.zeros((len(BINS), 4)),
                                              'reach_single': [], 'reach_multi': [], 'reach_multi_interp': [], 'pitch': []})
                grp['n'] += 1
                grp['pitch'].append(pitch)
                for label, st in (('single', single), ('multi', multi)):
                    for b, (a, z) in enumerate(BINS):
                        grp[label][b] += np.bincount(track_cells(st, a, z).ravel(), minlength=4)[:4]
                grp['reach_single'].append(continuous(single))
                grp['reach_multi'].append(continuous(multi))
                grp['reach_multi_interp'].append(continuous(multi, allow=(DIRECT, INTERP)))
        rr = result['recordings'][name] = {}
        for key, grp in groups.items():
            pct = lambda a: [dict(zip(('unseen', 'direct', 'interp', 'other'), [round(float(v), 1) for v in 100 * row / row.sum()])) for row in a]
            q = lambda v: {'p10': float(np.percentile(v, 10)), 'p50': float(np.percentile(v, 50)), 'p90': float(np.percentile(v, 90)),
                           'share_blocked_at_first_cell_pct': round(100 * float(np.mean(np.array(v) <= 0.20)), 1)}
            rr[key] = {'targets': grp['n'], 'pitch_abs_deg_p50': round(float(np.median(grp['pitch'])), 2),
                       'single_pct_by_bin': pct(grp['single']), 'multi_pct_by_bin': pct(grp['multi']),
                       'continuous_direct_end_x_single': q(grp['reach_single']), 'continuous_direct_end_x_multi': q(grp['reach_multi']),
                       'continuous_direct_or_interp_end_x_multi': q(grp['reach_multi_interp'])}
        a = rr['all']
        print('==', name, 'targets', a['targets'])
        for b, (lo, hi) in enumerate(BINS):
            print(f"  x {lo:.2f}-{hi:.2f} single direct {a['single_pct_by_bin'][b]['direct']:5.1f}  multi direct {a['multi_pct_by_bin'][b]['direct']:5.1f}"
                  f" interp {a['multi_pct_by_bin'][b]['interp']:4.1f} other {a['multi_pct_by_bin'][b]['other']:5.1f} unseen {a['multi_pct_by_bin'][b]['unseen']:5.1f}")
        for key in rr:
            print('  ', key, rr[key]['targets'], 'reach single', rr[key]['continuous_direct_end_x_single']['p50'], 'multi',
                  rr[key]['continuous_direct_end_x_multi']['p50'], 'first-cell blocked %', rr[key]['continuous_direct_end_x_multi']['share_blocked_at_first_cell_pct'])
    print(result['blind_zone'])
    Path(out).write_text(json.dumps(result, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main(sys.argv[1])
