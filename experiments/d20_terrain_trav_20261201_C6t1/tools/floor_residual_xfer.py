#!/usr/bin/env python3
"""한 장면의 바닥 잔차를 '화소 보정표'로 써서 다른 장면의 영역별 pitch/roll 폭이 줄어드는지 확인(읽기 전용, 연구용 — 적용하지 않음).

사용(ROS source 뒤): python3 -s -B tools/floor_residual_xfer.py <run_id>
양성 대조: 같은 장소 반복(flat b → flat a)은 폭을 줄여야 한다(방법이 작동함). 다른 장면(chair → flat a)에서도 줄면 센서 고정 성분 보정이 가능하다는 뜻.
추가: 16×16 화소 블록 부트스트랩 pitch 표준편차(공간적으로 상관된 오차를 반영) — 프레임 간 표준편차와 비교.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain'))
sys.path.insert(0, str(ROOT / 'tools'))
import floor_residual as F                        # noqa: E402
from run_real_bags import BAGS                    # noqa: E402


def region_spread(med, mask, k):
    rows, cols = np.nonzero(mask)
    v, u = np.indices(med.shape)
    vm, um = np.median(rows), np.median(cols)
    fits = {n: F.plane_from_inverse(med, mask & s, k) for n, s in
            (('far_rows', v < vm), ('near_rows', v >= vm), ('left', u < um), ('right', u >= um))}
    return {'pitch_spread_deg': round(float(np.ptp([f[0] for f in fits.values()])), 3),
            'roll_spread_deg': round(float(np.ptp([f[1] for f in fits.values()])), 3),
            'all_pitch_roll_h': [round(x, 3) for x in F.plane_from_inverse(med, mask, k)]}


def block_bootstrap(med, mask, k, size=16, n=200, seed=0):
    """블록(공간 묶음) 단위 복원추출. 블록마다 화소를 6개씩만 써서 계산을 줄인다."""
    rng = np.random.default_rng(seed)
    v, u = np.nonzero(mask)
    key = (v // size) * 1000 + u // size
    order = np.argsort(key, kind='stable')
    v, u, key = v[order], u[order], key[order]
    _, start, count = np.unique(key, return_index=True, return_counts=True)
    keep = count >= 64
    start, count = start[keep], count[keep]
    pitches, rolls = [], []
    for _ in range(n):
        pick = rng.integers(0, len(start), len(start))
        idx = (start[pick][:, None] + (rng.random((len(pick), 24)) * count[pick][:, None]).astype(int)).ravel()
        vv, uu = v[idx], u[idx]
        rho = 1.0 / med[vv, uu]
        a = np.stack((np.ones_like(rho), (uu - k['cx']) / k['fx'], (vv - k['cy']) / k['fy']), 1)
        c0, cu, cv = np.linalg.lstsq(a, rho, rcond=None)[0]
        g = -np.array([cu, cv, c0])
        nrm = g / np.linalg.norm(g)
        p, r = F.C.angles_from_normal(nrm)
        pitches.append(math.degrees(p))
        rolls.append(math.degrees(r))
    return {'blocks': int(len(start)), 'pitch_std_deg': round(float(np.std(pitches)), 3), 'roll_std_deg': round(float(np.std(rolls)), 3)}


def main():
    out = ROOT / 'runs' / sys.argv[1]
    out.mkdir(parents=False, exist_ok=False)
    rec = {}
    for name, bag in BAGS.items():
        depths, k, frame = F.load(bag)
        med = F.median_depth(depths)
        mask, near = F.floor_mask(med, k)
        rec[name] = dict(med=med, mask=mask, k=k, frame=frame)
    rep = {'block_bootstrap': {n: block_bootstrap(r['med'], r['mask'], r['k']) for n, r in rec.items()}, 'transfer': {}}
    for target, source in (('flat_1127_a', 'flat_1127_b'), ('flat_1127_a', 'chair_wardrobe_1127'), ('flat_1127_b', 'chair_wardrobe_1127'),
                           ('chair_wardrobe_1127', 'flat_1127_a')):
        t, s = rec[target], rec[source]
        common = t['mask'] & s['mask']
        _, res = F.fit_inverse(s['med'], common)
        # 블록 중앙값으로 매끄럽게 한 보정표(블록이 비면 보정하지 않고 그 화소를 비교에서 제외)
        bm = F.block_median(res, 16, 0.3)
        table = np.full(res.shape, np.nan)
        h, w = bm.shape
        table[:h * 16, :w * 16] = np.repeat(np.repeat(bm, 16, 0), 16, 1)
        use = common & np.isfinite(table)
        corrected = np.where(use, 1.0 / (1.0 / t['med'] - table), np.nan)
        rep['transfer']['%s<-%s' % (target, source)] = {'pixels': int(use.sum()), 'before': region_spread(t['med'], use, t['k']),
                                                         'after': region_spread(corrected, use, t['k'])}
    (out / 'summary.json').write_text(json.dumps(rep, indent=1, ensure_ascii=False))
    print(json.dumps(rep, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
