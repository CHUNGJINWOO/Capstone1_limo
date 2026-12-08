#!/usr/bin/env python3
"""[d49 A1] 단차 '가짜 벽'의 원인 분리: 바닥 높이 오차가 거리·IMU 보정·카메라 장착값·시각 차 중 어디서 오는가.

방법
  1) 같은 자리 두 번 보기(교차 확인): 어떤 바닥 칸(0.1 m, odom 좌표)을 가까이(0.45~0.85 m)에서 본 높이를 기준으로,
     같은 칸을 멀리(1.0~2.75 m)에서 본 높이와 뺀다. 실제 지형은 보는 거리와 무관하므로, 남는 차는 '관측 오차'다.
     참값 측량이 아니라 '가까운 관측 대비' 오차라는 한계가 있다. 시간차 45 s 이내, 사이에 2° 넘는 기울기 없음.
  2) 장마다 가까운 바닥에 평면 맞춤 → 장착값+기울기의 합이 만드는 기울기 a, 높이 c 를 얻고, 그 평면을 멀리 연장했을 때의 잔차.
  3) IMU 를 읽는 시각을 −0.3~+0.3 s 옮겨 가며, 기울어진 장에서 평면 기울기 a 가 가장 0 에 가까워지는 시각 차.

사용: /usr/bin/python3 -s -B analyze_error.py <west2|manual9> <출력 json(새)> [장 간격]
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'terrain'))
import data as D  # noqa: E402

CELL = 0.10
NEAR, FAR = (0.45, 0.85), (1.0, 2.75)
MAX_DT = 45.0
FAR_BINS = [1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 2.75]


def cells(rec, i, p, lo, hi, plane):
    """한 장에서 거리 [lo,hi)·|z|<0.15 점을 odom 칸별로 모아 {칸: (z 중앙, 평면 잔차 중앙, 퍼짐, 거리, 점수)}."""
    r = np.hypot(p[:, 0], p[:, 1])
    q = p[(r >= lo) & (r < hi) & (np.abs(p[:, 2]) < 0.15) & (np.abs(p[:, 1]) < 0.8)]
    if not len(q):
        return {}
    x, y, h = rec.pose(rec.frames_t[i])
    c, s = np.cos(h), np.sin(h)
    ij = np.floor(np.c_[x + c * q[:, 0] - s * q[:, 1], y + s * q[:, 0] + c * q[:, 1]] / CELL).astype(np.int64)
    key = (ij[:, 0] + 100000) * 1000000 + ij[:, 1] + 100000
    order = np.argsort(key, kind='stable')
    key, q = key[order], q[order]
    cuts = np.flatnonzero(np.diff(key)) + 1
    out = {}
    for k, g in zip(key[np.r_[0, cuts]], np.split(q, cuts)):
        if len(g) >= 8:
            res = g[:, 2] - (g[:, 0] * plane[0] + g[:, 1] * plane[1] + plane[2])
            lo10, med, hi90 = np.percentile(g[:, 2], [10, 50, 90])
            out[int(k)] = (med, float(np.median(res)), hi90 - lo10, float(np.median(np.hypot(g[:, 0], g[:, 1]))), len(g))
    return out


def main(name, out, every='3'):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    rec = D.Recording(name)
    pitch_all, roll_all = rec.tilt_deg(rec.it)
    big = rec.it[np.hypot(pitch_all, roll_all) > 2.0]            # 2° 넘는 기울기 시각
    near_obs, far_obs, planes = {}, [], []
    for i in range(0, len(rec.frames_t), int(every)):
        t = rec.frames_t[i]
        lv, raw = rec.points(i, True), rec.points(i, False)
        fit, fit_raw = D.near_plane(lv), D.near_plane(raw)
        if fit is None or fit_raw is None:
            continue
        p, r = rec.tilt_deg(t)
        w = float(np.interp(t, rec.ot, rec.ow))
        v = float(np.interp(t, rec.ot, rec.ov))
        planes.append((t, fit[0][0], fit[0][1], fit[0][2], fit[1], fit_raw[0][0], fit_raw[0][2], fit_raw[1], p, r, v, w))
        good = fit[1] > 0.7 and abs(w) < 0.35                    # 바닥이 뚜렷하고 빠른 회전이 아닐 때만 비교에 사용
        if not good:
            continue
        for k, o in cells(rec, i, lv, *NEAR, fit[0]).items():
            if o[2] < 0.015 and abs(o[1]) < 0.012:               # 가까이서 평평하고 그 장의 바닥면 위인 칸 = 바닥
                near_obs.setdefault(k, []).append((t, o[0]))
        raw_cells = cells(rec, i, raw, *FAR, fit_raw[0])
        for k, o in cells(rec, i, lv, *FAR, fit[0]).items():
            rc = raw_cells.get(k)
            far_obs.append((k, t, o[0], o[1], o[3], np.nan if rc is None else rc[0], o[2]))
    rows = []
    for k, t, z, res, dist, zraw, spread in far_obs:
        if spread > 0.03:                                       # 먼 관측도 칸 안이 고른 것만(가구가 칸을 덮는 경우 제외)
            continue
        cand = near_obs.get(k)
        if not cand:
            continue
        t2, zn = min(cand, key=lambda c: abs(c[0] - t))
        if abs(t2 - t) > MAX_DT or ((big > min(t, t2)) & (big < max(t, t2))).any():
            continue
        rows.append((dist, z - zn, res, zraw - zn, z, zn, t))
    R = np.array(rows)
    P = np.array(planes)
    pct = lambda a: [round(float(v) * 1000, 1) for v in np.percentile(a, [10, 50, 90])]
    table = []
    for lo, hi in zip(FAR_BINS[:-1], FAR_BINS[1:]):
        s = (R[:, 0] >= lo) & (R[:, 0] < hi) & (np.abs(R[:, 1]) < 0.12) if len(R) else np.zeros(0, bool)
        if s.sum() < 30:
            continue
        g = R[s]
        zr = g[np.isfinite(g[:, 3]) & (np.abs(g[:, 3]) < 0.15), 3]
        table.append({'bin_m': [lo, hi], 'pairs': int(len(g)), 'err_leveled_mm_p10_50_90': pct(g[:, 1]),
                      'err_raw_tf_mm_p10_50_90': pct(zr) if len(zr) else None,
                      'above_25mm_pct_leveled': round(100 * float((g[:, 1] > 0.025).mean()), 1),
                      'near_plane_residual_mm_p10_50_90': pct(g[:, 2])})
    still = (np.abs(P[:, 10]) < 0.01) & (np.abs(P[:, 11]) < 0.02)
    flat = (np.hypot(P[:, 8], P[:, 9]) < 1.0) & (P[:, 4] > 0.8)
    tilted = (np.hypot(P[:, 8], P[:, 9]) > 2.5) & (P[:, 4] > 0.6)
    ang = lambda a: [round(float(v), 2) for v in np.degrees(np.arctan(np.percentile(a, [10, 50, 90])))]
    summary = {'recording': name, 'odom_used': rec.odom_key, 'level_vector': rec.level.round(5).tolist(),
               'level_window_s': [round(x - rec.frames_t[0], 1) for x in rec.level_window],
               'camera_translation': rec.cam_t.round(4).tolist(), 'frames_fit': len(P), 'pairs': len(R), 'table': table,
               'flat_frames': int(flat.sum()),
               'flat_slope_a_deg_raw_tf_only_p10_50_90': ang(P[flat, 5]) if flat.sum() else None,
               'flat_offset_c_mm_raw_tf_only_p10_50_90': pct(P[flat, 6]) if flat.sum() else None,
               'level_pitch_roll_deg': [round(float(np.degrees(np.arcsin(-rec.level[0]))), 2), round(float(np.degrees(np.arcsin(-rec.level[1]))), 2)],
               'flat_slope_a_deg_p10_50_90(leveled)': ang(P[flat, 1]) if flat.sum() else None,
               'flat_offset_c_mm_p10_50_90(leveled)': pct(P[flat, 3]) if flat.sum() else None,
               'flat_still_frames': int((flat & still).sum()),
               'flat_still_slope_a_deg': ang(P[flat & still, 1]) if (flat & still).sum() > 5 else None,
               'flat_moving_slope_a_deg': ang(P[flat & ~still, 1]) if (flat & ~still).sum() > 5 else None,
               'tilted_frames': int(tilted.sum())}
    if tilted.sum() > 3:
        summary['tilted_slope_a_deg_leveled'] = ang(P[tilted, 1])
        summary['tilted_slope_a_deg_raw'] = ang(P[tilted, 5])
    # 3) 시각 차: IMU 읽는 시각을 옮겨가며, 기울기가 변하는 장에서 |보정 후 평면 기울기 − 평지 중앙값| 을 최소화
    rate = np.abs(np.gradient(pitch_all, rec.it))
    smooth = np.convolve(rate, np.ones(50) / 50, 'same')
    ids = [i for i in range(len(rec.frames_t)) if np.interp(rec.frames_t[i], rec.it, smooth) > 3.0][:250]
    if len(ids) >= 15 and flat.sum():
        ref = np.median(P[flat, 1])
        raws = []
        for i in ids:
            f = D.near_plane(rec.points(i, False))
            if f is not None and f[1] > 0.6:
                raws.append((i, f[0]))
        lags = {}
        for lag in (-0.3, -0.2, -0.1, -0.05, 0.0, 0.05, 0.1, 0.2, 0.3):
            e = []
            for i, c in raws:
                # 원본 평면의 법선을 IMU 회전으로 돌려 보정 후 기울기를 얻는다(점 전체를 다시 계산하지 않아도 같다).
                n = np.array([-c[0], -c[1], 1.0])
                n = D.rotation_between(rec.up(rec.frames_t[i] + lag), rec.level) @ n
                e.append(-n[0] / n[2] - ref)
            e = np.degrees(np.abs(e))
            lags[str(lag)] = [round(float(np.median(e)), 3), round(float(np.percentile(e, 90)), 3)]
        summary['lag_scan_abs_slope_err_deg_median_p90'] = lags
        summary['lag_scan_frames'] = len(raws)
    Path(out).write_text(json.dumps(summary, ensure_ascii=False, indent=1))
    np.savez_compressed(D.BIG / (Path(out).stem + '_raw.npz'), pairs=R, planes=P)
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    main(*sys.argv[1:])
