#!/usr/bin/env python3
"""실차 정지 영상으로 만든 '가짜 이동'과 고장 상황. 사용(ROS source 뒤): python3 -s -B tools/run_virtual.py <run_id>

[가짜 이동] 기준 = 실제 프레임 i(색상+Depth). 현재 = 다른 실제 프레임 j의 색상을 바닥 평면 homography 로 변형(바닥 아닌 화소는 회색).
회전 전용 추정은 영상 전체를 카메라 회전 homography 로 변형한다.
**낙관적 조건이다:** 바닥이 완전한 평면, 흐림·밝기 변화·반사의 시점 변화·실제 시차가 없다. 실차 이동 검증이 아니다.
[고장 상황] 참 이동은 0. lost 로 답해야 하거나, 움직였다고 답하면 안 된다."""
import json
import math
import sys

import cv2
import numpy as np

from common import ROOT, load, mount_from_floor
import rgbd_vo as V

FLOOR_GRAY = 60


def floor_mask(K, T_bc, shape):
    h, w = shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    rays = np.stack(((u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(u.shape)), -1) @ T_bc[:3, :3].T
    with np.errstate(divide='ignore'):
        s = -T_bc[2, 3] / rays[..., 2]
    return (rays[..., 2] < 0) & (s > 0.2) & (s < 4.0)


def warp_floor(gray, K, T_bc, M, mask):
    A = np.linalg.inv(T_bc) @ np.linalg.inv(M) @ T_bc                # 옛 카메라 → 새 카메라
    n = T_bc[:3, :3].T @ np.array([0.0, 0.0, 1.0])
    H = K @ (A[:3, :3] + np.outer(A[:3, 3], -n / T_bc[2, 3])) @ np.linalg.inv(K)
    src = np.where(mask, gray, FLOOR_GRAY).astype(np.uint8)
    return cv2.warpPerspective(src, H, (gray.shape[1], gray.shape[0]), flags=cv2.INTER_LINEAR, borderValue=FLOOR_GRAY)


def warp_piecewise(gray, depth, K, T_bc, M, mask):
    """조각 평면 변형: 먼 배경은 회전만, 바닥은 바닥 평면, 깊이가 있는 바닥 아닌 덩어리는 그 거리의 정면 평면으로."""
    h, w = gray.shape
    A = np.linalg.inv(T_bc) @ np.linalg.inv(M) @ T_bc
    Ki = np.linalg.inv(K)
    out = cv2.warpPerspective(gray, K @ A[:3, :3] @ Ki, (w, h), borderValue=FLOOR_GRAY)
    n = T_bc[:3, :3].T @ np.array([0.0, 0.0, 1.0])

    def paste(sel, normal, dist):
        H = K @ (A[:3, :3] + np.outer(A[:3, 3], -normal / dist)) @ Ki
        m = cv2.warpPerspective(sel.astype(np.uint8) * 255, H, (w, h), flags=cv2.INTER_NEAREST)
        img = cv2.warpPerspective(gray, H, (w, h), borderValue=FLOOR_GRAY)
        out[m > 0] = img[m > 0]

    paste(mask, n, T_bc[2, 3])
    obj = cv2.dilate((np.isfinite(depth) & ~mask).astype(np.uint8), np.ones((7, 7), np.uint8))
    count, lab = cv2.connectedComponents(obj)
    for c in range(1, count):
        sel = lab == c
        z = depth[sel & np.isfinite(depth) & ~mask]
        if sel.sum() >= 200 and len(z):
            paste(sel, np.array([0.0, 0.0, -1.0]), float(np.median(z)))
    return out


def warp_rotation(gray, K, T_bc, yaw):
    A = np.linalg.inv(T_bc[:3, :3]) @ V.base_pose(0, 0, yaw)[:3, :3].T @ T_bc[:3, :3]
    return cv2.warpPerspective(gray, K @ A @ np.linalg.inv(K), (gray.shape[1], gray.shape[0]), flags=cv2.INTER_LINEAR)


def stats(rows, true_trans):
    good = [r for r in rows if not r['lost']]
    out = {'n': len(rows), 'lost_fraction': round(1 - len(good) / len(rows), 3), 'reasons': {}}
    for r in rows:
        out['reasons'][r['reason']] = out['reasons'].get(r['reason'], 0) + 1
    for k in ('planar', 'motion6'):
        if good and k + '_err_mm' in good[0]:
            e = np.array([r[k + '_err_mm'] for r in good])
            y = np.array([r[k + '_err_yaw_deg'] for r in good])
            out[k] = {'trans_err_mm_p50_p95_max': [round(float(v), 2) for v in np.percentile(e, [50, 95, 100])],
                      'yaw_err_deg_p50_p95_max': [round(float(v), 3) for v in np.percentile(y, [50, 95, 100])],
                      # lost 가 아닌데 크게 틀린 비율: 2 cm 와 참 이동의 절반 중 큰 값, 또는 yaw 3°
                      'confident_but_wrong': round(float(np.mean((e > max(20.0, 500 * true_trans)) | (y > 3.0))), 3)}
            out[k]['trans_est_over_true_p50'] = None
            if true_trans > 0:
                out[k]['trans_est_over_true_p50'] = round(float(np.median([r[k + '_trans'] / true_trans for r in good])), 3)
    return out


def main():
    out = ROOT / 'runs' / sys.argv[1]
    out.mkdir(exist_ok=False)
    frames, K, _, _ = load()
    T = mount_from_floor()
    mask = floor_mask(K, T, frames[0]['gray'].shape)
    rng = np.random.default_rng(0)
    pairs = [(int(i), int((i + rng.integers(20, 200)) % len(frames))) for i in rng.choice(len(frames), 40, replace=False)]
    motions = [('fwd_1cm', .01, 0, 0), ('fwd_2cm', .02, 0, 0), ('fwd_5cm', .05, 0, 0), ('fwd_10cm', .10, 0, 0), ('fwd_20cm', .20, 0, 0),
               ('back_5cm', -.05, 0, 0), ('lat_2cm', 0, .02, 0), ('yaw_2', 0, 0, 2), ('yaw_5', 0, 0, 5), ('yaw_10', 0, 0, 10),
               ('fwd5_yaw5', .05, 0, 5), ('still', 0, 0, 0)]
    err = mount_from_floor(pitch_deg=1.08 + 2.0)
    variants = [('lk_floor_only', V.Params(), 1.0, T, 'floor_only'), ('lk', V.Params(), 1.0, T, 'piecewise'),
                ('lk_depth_x0.91', V.Params(), 0.91, T, 'piecewise'), ('lk_pitch_err_2deg', V.Params(), 1.0, err, 'piecewise'),
                ('orb', V.Params(method='orb'), 1.0, T, 'piecewise')]
    res = {}
    cnt = []
    for i, _ in pairs:
        f = V.Frame(frames[i]['gray'], frames[i]['depth'], K, V.Params())
        on = sum(bool(mask[int(round(float(v))), int(round(float(u)))]) for u, v in f.uv)
        cnt.append((on, f.n_with_depth - on))
    res['depth_features_floor_vs_other_p50'] = [float(np.median([c[0] for c in cnt])), float(np.median([c[1] for c in cnt]))]
    for vname, p, scale, T_est, scene in variants:
        res[vname] = {}
        for mname, x, y, yaw in motions:
            if vname in ('orb', 'lk_floor_only') and mname not in ('fwd_5cm', 'still'):
                continue
            M = V.base_pose(x, y, math.radians(yaw))
            rows = []
            for i, j in pairs:
                ref = V.Frame(frames[i]['gray'], frames[i]['depth'] * scale, K, p)
                warped = (warp_floor(frames[j]['gray'], K, T, M, mask) if scene == 'floor_only'
                          else warp_piecewise(frames[j]['gray'], frames[j]['depth'], K, T, M, mask))
                cur = V.Frame(warped, None, K, p)
                r = V.estimate(ref, cur, T_est, p)
                if not r['lost']:
                    for k in ('planar', 'motion6'):
                        m = r[k]
                        r[k + '_err_mm'] = 1000 * math.hypot(m['x'] - x, m['y'] - y)
                        r[k + '_err_yaw_deg'] = abs(math.degrees(math.atan2(math.sin(m['yaw'] - math.radians(yaw)), math.cos(m['yaw'] - math.radians(yaw)))))
                        r[k + '_trans'] = math.hypot(m['x'], m['y'])
                rows.append(r)
            res[vname][mname] = stats(rows, math.hypot(x, y))
        print(vname, 'done', flush=True)
    # 회전 전용(영상 전체, 카메라 회전만)
    p = V.Params()
    rot = {}
    for yaw in (0, 0.5, 1, 2, 5, 10, 15, 20, 30, -10):
        e, lost = [], 0
        for i, j in pairs:
            ref = V.Frame(frames[i]['gray'], None, K, p)
            cur = V.Frame(warp_rotation(frames[j]['gray'], K, T, math.radians(yaw)), None, K, p)
            r = V.estimate_rotation(ref, cur, T, p)
            if r['lost']:
                lost += 1
            else:
                e.append(abs(math.degrees(r['yaw']) - yaw))
        rot['yaw_%g' % yaw] = {'n': len(pairs), 'lost_fraction': round(lost / len(pairs), 3),
                               'yaw_err_deg_p50_p95_max': None if not e else [round(float(v), 4) for v in np.percentile(e, [50, 95, 100])]}
    res['rotation_only_full_image'] = rot
    # 고장 상황(참 이동 0)
    def mblur(g):
        k = np.zeros((25, 25)); k[12, :] = 1 / 25
        return cv2.filter2D(g, -1, k)

    def occl(frac):
        def f(g):
            out_ = g.copy()
            h, w = g.shape
            n = int(w * frac)
            M_ = np.float32([[1, 0, 20], [0, 1, 0]])
            out_[:, :n] = cv2.warpAffine(g, M_, (w, h), borderMode=cv2.BORDER_REFLECT)[:, :n]     # 왼쪽 frac 가 20 px 이동(큰 움직이는 물체 모사)
            return out_
        return f
    noise = np.random.default_rng(1)
    faults = {'black': lambda g: np.zeros_like(g), 'covered_gray': lambda g: np.full_like(g, 128), 'blur_sigma3': lambda g: cv2.GaussianBlur(g, (0, 0), 3),
              'blur_sigma8': lambda g: cv2.GaussianBlur(g, (0, 0), 8), 'motion_blur_25px': mblur, 'mirrored_other_scene': lambda g: g[:, ::-1].copy(),
              'dark_x0.25': lambda g: (g * 0.25).astype(np.uint8), 'bright_x1.8': lambda g: np.clip(g * 1.8, 0, 255).astype(np.uint8),
              'noise_sigma20': lambda g: np.clip(g + noise.normal(0, 20, g.shape), 0, 255).astype(np.uint8),
              'moving_30pct_20px': occl(0.3), 'moving_60pct_20px': occl(0.6), 'moving_90pct_20px': occl(0.9)}
    fr = {}
    for name, f in faults.items():
        pnp, rr = [], []
        for i, j in pairs:
            ref = V.Frame(frames[i]['gray'], frames[i]['depth'], K, p)
            cur = V.Frame(f(frames[j]['gray']), None, K, p)
            pnp.append(V.estimate(ref, cur, T, p))
            rr.append(V.estimate_rotation(ref, cur, T, p))
        g1 = [r for r in pnp if not r['lost']]
        g2 = [r for r in rr if not r['lost']]
        fr[name] = {'pnp_lost': round(1 - len(g1) / len(pnp), 3),
                    'pnp_ok_trans_mm_p50_max': None if not g1 else [round(float(v), 2) for v in np.percentile([1000 * math.hypot(r['planar']['x'], r['planar']['y']) for r in g1], [50, 100])],
                    'pnp_ok_yaw_deg_max': None if not g1 else round(max(abs(math.degrees(r['planar']['yaw'])) for r in g1), 3),
                    'rot_lost': round(1 - len(g2) / len(rr), 3),
                    'rot_ok_yaw_deg_p50_max': None if not g2 else [round(float(v), 3) for v in np.percentile([abs(math.degrees(r['yaw'])) for r in g2], [50, 100])]}
    res['faults_true_motion_zero'] = fr
    (out / 'results.json').write_text(json.dumps(res, indent=1))
    j = pairs[0][1]
    cv2.imwrite(str(out / 'warp_example_fwd10_yaw5.png'), warp_piecewise(frames[j]['gray'], frames[j]['depth'], K, T, V.base_pose(0.1, 0, math.radians(5)), mask))
    print(json.dumps(res, indent=1))


if __name__ == '__main__':
    main()
