#!/usr/bin/env python3
"""실차 정지 Depth 기록의 바닥 잔차가 '센서(화소)에 고정'인지 '장면(바닥)에 따라'인지 가르는 분석. 읽기 전용, 어떤 값도 적용하지 않는다.

사용(ROS source 뒤): python3 -s -B tools/floor_residual.py <run_id>

방법: 기록마다 화소별 시간 중앙값 → 역깊이 rho=1/z. 평면은 역깊이에서 선형(rho = a·u + b·v + c)이므로, 바닥 화소에 선형면을 강건하게 맞춘
잔차가 평면이 아닌 성분이다. 바닥 화소 = 근거리 RANSAC 평면에서 BAND 안(휨을 잘라내지 않도록 넓게). 두 기록은 **공통 화소**에서만 다시 맞춰
비교한다(맞추는 영역이 다르면 같은 휨도 다른 잔차가 된다). 같은 Depth 구성(화소 격자·내부 파라미터)끼리만 화소로 비교한다.
  - 같은 장소 반복(11-27 a/b)의 일치 = 재현성(잡음 바닥)
  - 다른 장면(11-27 의자 장면)과의 일치 = 화소에 고정된 성분의 증거(같은 바닥을 다시 본 것이 아닌지는 사진·기록으로 확인되지 않음)
  - 시간 앞·뒤 절반의 차 = 한 기록 안 잡음
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain'))
sys.path.insert(0, str(ROOT / 'tools'))
import calibrate as C                             # noqa: E402
import calibrate_bag as CB                        # noqa: E402
from run_real_bags import BAGS                    # noqa: E402

BAND = 0.025          # 바닥 후보: 처음 평면에서 ±2.5 cm(장애물 기존 문턱)
Z_RANGE = (0.28, 1.6)
BLOCK = 16            # 블록 중앙값(화소)


def median_depth(depths):
    s = np.stack(depths)
    ok = np.isfinite(s)
    srt = np.sort(np.where(ok, s, np.inf), axis=0)
    n = ok.sum(0)
    med = np.take_along_axis(srt, (np.maximum(n, 1) // 2)[None], 0)[0]
    return np.where(n >= max(1, len(s) // 2), med, np.nan)


def load(path):
    depths, info, tf, _, _ = CB.read_bag(path, 120)
    arr = [np.where((d := np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width) * 1e-3) > 0, d, np.nan) for m in depths]
    k = dict(fx=info.k[0], fy=info.k[4], cx=info.k[2], cy=info.k[5])
    return arr, k, info.header.frame_id


def floor_mask(med, k):
    h, w = med.shape
    v, u = np.mgrid[0:h, 0:w]
    ok = np.isfinite(med) & (med >= Z_RANGE[0]) & (med <= Z_RANGE[1]) & (v >= h // 2)
    pts = np.stack(((u[ok] - k['cx']) / k['fx'] * med[ok], (v[ok] - k['cy']) / k['fy'] * med[ok], med[ok]), 1)
    near = pts[pts[:, 2] < 0.8]
    fit = C.ransac_plane(near, C.CalParams(), np.random.default_rng(0))
    n, height, _ = fit
    dist = pts @ n + height
    m = np.zeros(med.shape, bool)
    m[ok] = np.abs(dist) < BAND
    return m, dict(near_pitch_deg=math.degrees(C.angles_from_normal(n)[0]), near_height_m=float(height))


def fit_inverse(med, mask, quadratic=False):
    """공통 화소에서 rho 의 강건 선형(또는 2차)면. 반환: 계수, 잔차 지도(1/m), 마스크 밖은 NaN."""
    v, u = np.nonzero(mask)
    rho = 1.0 / med[v, u]
    uu, vv = (u - 320) / 320.0, (v - 300) / 100.0
    cols = [np.ones_like(uu), uu, vv]
    if quadratic:
        cols += [uu * uu, uu * vv, vv * vv]
    a = np.stack(cols, 1)
    w = np.ones(len(rho))
    for _ in range(8):                                                  # Huber
        coef = np.linalg.lstsq(a * w[:, None], rho * w, rcond=None)[0]
        res = rho - a @ coef
        s = 1.4826 * np.median(np.abs(res - np.median(res))) + 1e-9
        w = np.sqrt(np.minimum(1.0, 1.5 * s / np.maximum(np.abs(res), 1e-12)))
    out = np.full(med.shape, np.nan)
    out[v, u] = rho - a @ coef
    return coef, out


def block_median(m, size=BLOCK, min_frac=0.5):
    h, w = m.shape
    b = m[:h // size * size, :w // size * size].reshape(h // size, size, w // size, size).swapaxes(1, 2).reshape(h // size, w // size, -1)
    cnt = np.isfinite(b).sum(2)
    srt = np.sort(np.where(np.isfinite(b), b, np.inf), axis=2)
    med = np.take_along_axis(srt, (np.maximum(cnt, 1) // 2)[..., None], 2)[..., 0]
    return np.where(cnt >= min_frac * size * size, med, np.nan)


def plane_from_inverse(med, mask, k):
    """선형 역깊이 면 → (pitch_deg, roll_deg, height). 점-평면 RANSAC과 별개의 확인."""
    coef, _ = fit_inverse(med, mask)
    c0, cu, cv = coef
    # rho = c0 + cu*(u-320)/320 + cv*(v-300)/100 ; rho = -(n·r)/h, r = ((u-cx)/fx, (v-cy)/fy, 1)
    a_u = cu / 320.0 * k['fx']
    a_v = cv / 100.0 * k['fy']
    a_0 = c0 + cu / 320.0 * (k['cx'] - 320) + cv / 100.0 * (k['cy'] - 300)
    g = -np.array([a_u, a_v, a_0])
    height = 1.0 / np.linalg.norm(g)
    n = g * height
    pitch, roll = C.angles_from_normal(n)
    return math.degrees(pitch), math.degrees(roll), float(height)


def compare(a, b, ka):
    """공통 바닥 화소에서 각각 선형면을 다시 맞춘 잔차의 블록 상관과 크기."""
    common = a['mask'] & b['mask']
    if common.sum() < 4000:
        return {'common_pixels': int(common.sum()), 'result': 'TOO_FEW'}, None
    _, ra = fit_inverse(a['med'], common)
    _, rb = fit_inverse(b['med'], common)
    ma, mb = block_median(ra), block_median(rb)
    sel = np.isfinite(ma) & np.isfinite(mb)
    x, y = ma[sel] - ma[sel].mean(), mb[sel] - mb[sel].mean()
    corr = float((x * y).sum() / math.sqrt((x * x).sum() * (y * y).sum() + 1e-30))
    # 높이 환산: dz_height ≈ h * dρ / ρ  (바닥 위 높이 오차) — ρ 는 해당 화소의 실측 역깊이
    mm = lambda r, med: 1000 * float(np.sqrt(np.nanmean((r[common] / (1 / med[common]) * a['height']) ** 2)))
    out = {'common_pixels': int(common.sum()), 'blocks': int(sel.sum()), 'block_corr': round(corr, 3),
           'rms_inv_a': round(float(np.sqrt(np.mean(x * x))), 5), 'rms_inv_b': round(float(np.sqrt(np.mean(y * y))), 5),
           'rms_inv_diff': round(float(np.sqrt(np.mean((x - y) ** 2))), 5),
           'rms_height_mm_a': round(mm(ra, a['med']), 2), 'rms_height_mm_b': round(mm(rb, b['med']), 2),
           'common_plane_a_pitch_roll_h': [round(v, 3) for v in plane_from_inverse(a['med'], common, ka)],
           'common_plane_b_pitch_roll_h': [round(v, 3) for v in plane_from_inverse(b['med'], common, ka)]}
    return out, (ma, mb)


def main():
    out = ROOT / 'runs' / sys.argv[1]
    out.mkdir(parents=False, exist_ok=False)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rec, rep = {}, {'band_m': BAND, 'z_range_m': Z_RANGE, 'block_px': BLOCK, 'records': {}, 'pairs': {}}
    for name, bag in BAGS.items():
        depths, k, frame = load(bag)
        med = median_depth(depths)
        mask, near = floor_mask(med, k)
        half = len(depths) // 2
        rec[name] = dict(med=med, mask=mask, k=k, frame=frame, height=near['near_height_m'])
        _, res = fit_inverse(med, mask)
        _, res2 = fit_inverse(med, mask, quadratic=True)
        bm, bm2 = block_median(res), block_median(res2)
        e = {'frames': len(depths), 'frame': frame, 'floor_pixels': int(mask.sum()), **{kk: round(v, 4) for kk, v in near.items()},
             'linear_block_rms_inv': round(float(np.sqrt(np.nanmean(bm ** 2))), 5), 'quadratic_block_rms_inv': round(float(np.sqrt(np.nanmean(bm2 ** 2))), 5)}
        # 바닥 영역(가까운 줄/먼 줄)에 따른 평면
        v = np.arange(med.shape[0])[:, None]
        rows = np.nonzero(mask)[0]
        lo, mid, hi = np.percentile(rows, [0, 50, 100])
        for tag, sel in (('all', mask), ('far_rows', mask & (v < mid)), ('near_rows', mask & (v >= mid))):
            e['plane_' + tag + '_pitch_roll_h'] = [round(x, 3) for x in plane_from_inverse(med, sel, k)]
        # 시간 앞·뒤 절반
        a = dict(med=median_depth(depths[:half]), mask=mask, height=near['near_height_m'])
        b = dict(med=median_depth(depths[half:]), mask=mask, height=near['near_height_m'])
        a['mask'] = mask & np.isfinite(a['med'])
        b['mask'] = mask & np.isfinite(b['med'])
        e['halves'], _ = compare(a, b, k)
        rep['records'][name] = e
        fig, ax = plt.subplots(1, 2, figsize=(12, 3.6))
        lim = 0.04
        for axis, data, title in ((ax[0], res, 'linear residual'), (ax[1], res2, 'quadratic residual')):
            im = axis.imshow(data, vmin=-lim, vmax=lim, cmap='coolwarm')
            axis.set_ylim(med.shape[0], med.shape[0] // 2)
            axis.set_title('%s: %s (1/m)' % (name, title))
        fig.colorbar(im, ax=ax, shrink=0.8)
        fig.savefig(out / (name + '_residual.png'), dpi=90)
        plt.close(fig)
    native = [n for n in rec if rec[n]['frame'] == 'camera_depth_optical_frame']
    for i, x in enumerate(native):
        for y in native[i + 1:]:
            rep['pairs'][x + '__' + y], maps = compare(rec[x], rec[y], rec[x]['k'])
            if maps:
                fig, ax = plt.subplots(1, 3, figsize=(15, 3))
                for axis, data, title in ((ax[0], maps[0], x), (ax[1], maps[1], y), (ax[2], maps[0] - maps[1], 'difference')):
                    axis.imshow(data, vmin=-0.02, vmax=0.02, cmap='coolwarm')
                    axis.set_ylim(data.shape[0], data.shape[0] // 2)
                    axis.set_title(title, fontsize=8)
                fig.savefig(out / ('pair_%s__%s.png' % (x, y)), dpi=90)
                plt.close(fig)
    rep['not_compared'] = 'color 정합 기록(11-30)은 화소 격자가 달라 화소 비교하지 않음: 자체 잔차·영역별 평면만'
    (out / 'summary.json').write_text(json.dumps(rep, indent=1, ensure_ascii=False))
    print(json.dumps(rep, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
