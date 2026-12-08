"""[Claude-05 분석, 읽기 전용] 저장 로그로 F4 ICP 오도메트리 정확도·SLAM 보정 자세·ICP 신뢰도·처리 지연을 계산한다.

입력(실행 폴더): gt.csv(벽시각, x, y, yaw, v, w — 스폰 프레임 = 시작 시 map 프레임), lidar_odom.csv(벽시각, sim stamp, x, y, yaw),
scan.csv(벽시각, sim stamp, 빔), gate_status.csv(Safety Gate 상태 JSON), driver_topics.jsonl(Central 게이트 상태: map 프레임 위치).
좌표 정렬: F4 odom은 노드 시작 때 (0,0,0), 정답도 스폰 프레임 (0,0,0)이며 승인 전 로봇은 정지 → 항등 정렬. 이 가정은
'start_alignment'(첫 비영 이동 직전의 두 자세 차이)로 확인해 출력한다. 시각 정렬은 같은 PC의 수신 벽시각 선형 보간(오차 ≈ 수신 지연).
지표: ATE = 위치 오차의 RMS(시작 정렬 / SE(2) 최적 정렬), RPE = 정답 이동 1 m 구간마다의 상대 위치·방향 오차,
회전 비율 = 누적 |Δyaw| odom/정답(회전 구간), 직선 비율 = 이동 거리 odom/정답(직선 구간). 길이 [m], 각 [deg 표기], 시간 [s].
"""
import json
import math
import sys

import numpy as np


def csv(path, n):
    rows = []
    for line in open(path):
        p = line.strip().split(',')
        if len(p) >= n:
            rows.append([float(x) for x in p[:n]])
    return np.array(rows)


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def interp_pose(t, ref):
    """ref(벽시각, x, y, yaw)를 시각 t에 선형 보간. 방향은 unwrap 후 보간."""
    x = np.interp(t, ref[:, 0], ref[:, 1])
    y = np.interp(t, ref[:, 0], ref[:, 2])
    th = np.interp(t, ref[:, 0], np.unwrap(ref[:, 3]))
    return np.stack([x, y, th], axis=1)


def se2_align(est, ref):
    """위치만으로 구한 2D 최적 강체 정렬(Umeyama, 스케일 1)."""
    ce, cr = est.mean(axis=0), ref.mean(axis=0)
    h = (est - ce).T @ (ref - cr)
    u, _, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    rm = vt.T @ np.diag([1, d]) @ u.T
    return (est - ce) @ rm.T + cr


def rel(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


def analyze(run, verbose=True):
    gt = csv(f'{run}/gt.csv', 6)
    lo = csv(f'{run}/lidar_odom.csv', 5)
    sc = csv(f'{run}/scan.csv', 3)
    ref4 = gt[:, :4]
    moving = np.where(gt[:, 4] > 0.02)[0]
    t_move = gt[moving[0], 0] if len(moving) else gt[-1, 0]
    t_end = gt[moving[-1], 0] + 1.0 if len(moving) else gt[-1, 0]
    sel = (lo[:, 0] >= t_move - 1.0) & (lo[:, 0] <= t_end)
    l = lo[sel]
    est = l[:, 2:5].copy()
    est[:, 2] = np.unwrap(est[:, 2])
    ref = interp_pose(l[:, 0], ref4)
    start = {'odom': np.round(est[0], 4).tolist(), 'gt': np.round(ref[0], 4).tolist()}
    pos_err = np.linalg.norm(est[:, :2] - ref[:, :2], axis=1)
    yaw_err = np.degrees(wrap(est[:, 2] - ref[:, 2]))
    aligned = se2_align(est[:, :2], ref[:, :2])
    step = np.linalg.norm(np.diff(ref[:, :2], axis=0), axis=1)
    dist = np.concatenate([[0], np.cumsum(step)])
    rpe_t, rpe_r = [], []
    i = 0
    while i < len(l) - 1:
        j = np.searchsorted(dist, dist[i] + 1.0)
        if j >= len(l):
            break
        e = rel(ref[i], ref[j]) - rel(est[i], est[j])
        rpe_t.append(math.hypot(e[0], e[1]))
        rpe_r.append(abs(math.degrees(wrap(e[2]))))
        i = j
    # 구간 분류(1 s 창): 직선 = 정답 속도 >0.05 이고 회전 <0.1 rad/s, 회전 = 회전 >0.2 rad/s
    lin_o = lin_g = rot_o = rot_g = 0.0
    yaw_drift = {'rotating': 0.0, 'straight': 0.0, 'other': 0.0}
    degen = []
    k = 0
    while k < len(l) - 1:
        j = np.searchsorted(l[:, 0], l[k, 0] + 0.5)
        if j >= len(l):
            break
        dt = l[j, 0] - l[k, 0]
        dg = rel(ref[k], ref[j])
        de = rel(est[k], est[j])
        vg, wg = math.hypot(dg[0], dg[1]) / dt, abs(dg[2]) / dt
        ve = math.hypot(de[0], de[1]) / dt
        cls = 'rotating' if wg > 0.2 else ('straight' if vg > 0.05 and wg < 0.1 else 'other')
        yaw_drift[cls] += math.degrees(wrap(de[2] - dg[2]))
        if cls == 'straight':
            lin_o += math.hypot(de[0], de[1])
            lin_g += math.hypot(dg[0], dg[1])
        if cls == 'rotating':
            rot_o += abs(de[2])
            rot_g += abs(dg[2])
        if vg > 0.08 and ve < 0.025:
            degen.append((round(float(l[k, 0] - t_move), 1), round(vg, 3), round(ve, 3), round(math.degrees(wg), 1)))
        k = j
    # 처리 지연(수신 벽시각 차): 같은 sim stamp의 scan 수신 → lidar_odom 수신
    smap = {round(r[1], 3): r[0] for r in sc}
    lat = np.array([r[0] - smap[round(r[1], 3)] for r in l if round(r[1], 3) in smap]) * 1000
    dstamp = np.diff(sc[:, 1])
    # Safety Gate가 보고한 ICP 신뢰도
    q = {'icp_inliers': [], 'icp_inlier_ratio': [], 'icp_residual_p90_m': [], 'icp_error_m': []}
    for line in open(f'{run}/gate_status.csv'):
        t, js = line.split('\t', 1)
        if t_move <= float(t) <= t_end:
            d = json.loads(js)
            for key in q:
                if isinstance(d.get(key), (int, float)):
                    q[key].append(d[key])
    stats = {k_: (None if not v else {'n': len(v), 'min': round(float(np.min(v)), 3), 'p10': round(float(np.percentile(v, 10)), 3),
                                      'median': round(float(np.median(v)), 3), 'max': round(float(np.max(v)), 3)}) for k_, v in q.items()}
    # SLAM 보정 자세(map 프레임, Central 게이트의 localization.pose)의 정답 대비 오차
    mp = []
    try:
        for line in open(f'{run}/driver_topics.jsonl'):
            d = json.loads(line)
            if d['topic'] == 'gate':
                p = (d['data'].get('localization') or {}).get('pose')
                if p and d['data']['localization'].get('ok'):
                    mp.append([d['t'], p[0], p[1], p[2]])
    except OSError:
        pass
    slam = None
    if mp:
        mp = np.array(mp)
        mp = mp[(mp[:, 0] >= t_move) & (mp[:, 0] <= t_end)]
        if len(mp) > 10:
            r = interp_pose(mp[:, 0], ref4)
            pe = np.linalg.norm(mp[:, 1:3] - r[:, :2], axis=1)
            ye = np.degrees(wrap(mp[:, 3] - r[:, 2]))
            slam = {'n': len(mp), 'ate_rmse_m': round(float(np.sqrt(np.mean(pe ** 2))), 3), 'max_m': round(float(pe.max()), 3),
                    'end_m': round(float(pe[-1]), 3), 'yaw_rmse_deg': round(float(np.sqrt(np.mean(ye ** 2))), 2),
                    'yaw_max_deg': round(float(np.abs(ye).max()), 2)}
    out = {'run': run.split('/')[-1], 'duration_s': round(float(l[-1, 0] - l[0, 0]), 1), 'gt_path_m': round(float(dist[-1]), 2),
           'gt_abs_rotation_deg': round(float(np.degrees(np.abs(np.diff(ref[:, 2])).sum())), 0), 'start_alignment': start,
           'ate_start_aligned_rmse_m': round(float(np.sqrt(np.mean(pos_err ** 2))), 3), 'pos_err_max_m': round(float(pos_err.max()), 3),
           'pos_err_end_m': round(float(pos_err[-1]), 3), 'ate_se2_aligned_rmse_m': round(float(np.sqrt(np.mean(
               np.sum((aligned - ref[:, :2]) ** 2, axis=1)))), 3),
           'yaw_err_end_deg': round(float(yaw_err[-1]), 1), 'yaw_err_absmax_deg': round(float(np.abs(yaw_err).max()), 1),
           'rpe_per_1m': None if not rpe_t else {'n': len(rpe_t), 'trans_median_m': round(float(np.median(rpe_t)), 3),
                                                 'trans_max_m': round(float(np.max(rpe_t)), 3),
                                                 'yaw_median_deg': round(float(np.median(rpe_r)), 1), 'yaw_max_deg': round(float(np.max(rpe_r)), 1)},
           'straight_distance_ratio_odom_over_gt': None if lin_g < 0.2 else round(lin_o / lin_g, 3), 'straight_gt_m': round(lin_g, 2),
           'rotation_ratio_odom_over_gt': None if rot_g < 0.5 else round(rot_o / rot_g, 3), 'rotating_gt_deg': round(math.degrees(rot_g), 0),
           'signed_yaw_drift_deg': {k_: round(v, 1) for k_, v in yaw_drift.items()},
           'translation_blind_windows_0p5s': len(degen), 'translation_blind_examples': degen[:12],
           'latency_scan_to_odom_ms': None if not len(lat) else {'n': len(lat), 'median': round(float(np.median(lat)), 1),
                                                                 'p95': round(float(np.percentile(lat, 95)), 1), 'max': round(float(lat.max()), 1)},
           'scan_stamp_period_s': {'median': round(float(np.median(dstamp)), 4), 'max': round(float(dstamp.max()), 4)},
           'gate_icp_quality': stats, 'slam_map_pose_error': slam}
    if verbose:
        print(json.dumps(out, ensure_ascii=False))
    return out


if __name__ == '__main__':
    res = [analyze(r, verbose=False) for r in sys.argv[1:]]
    for r in res:
        print(json.dumps(r, ensure_ascii=False))
    json.dump(res, open('analysis_a3/out/icp_accuracy.json', 'x'), ensure_ascii=False, indent=1)
