#!/usr/bin/env python3
"""[Claude-06] 실기록(읽기 전용) 재생: 원본 ICP vs guard 후보 vs 개선식(p2l+gyro, icp_lib), 바퀴+자이로 적분. 참값 없음.
사용(저장소 루트, ROS 환경 source): python3 -s -B <이 파일> <새 결과.json> [최대 스캔]"""
import json, math, sys, time
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, 'experiments/d22_rgbd_vo_20261201_C6v1/ekf_slip/tools'); sys.path.insert(0, str(HERE.parents[2] / 'd25_icp_ekf_20261201_C6i1/icp'))
import common as C, data, icp_lib as L

BAGS = [('dev', p) for p in C.DEV_DRIVE] + [('held', p) for p in C.HELD_DRIVE]
MAXN = int(sys.argv[2]) if len(sys.argv) > 2 else 3000


def one_s_moves(out, anchors):
    """(t, x, y, yaw) 목록에서 1 s 간격 상대 (전진, 회전). 창의 시작은 모든 방식이 같은 스캔 시각(anchors). 표본이 끊긴 창은 뺀다."""
    t = np.array([o[0] for o in out]); res = {}
    for a0 in anchors:
        k = int(np.searchsorted(t, a0 - 1e-6))
        if k >= len(t) or t[k] - a0 > 0.01:
            continue
        j = np.searchsorted(t, t[k] + 0.95)
        if j >= len(t) or t[j] - t[k] > 1.15:
            continue
        a, b = out[k], out[j]
        dx, dy = b[1] - a[1], b[2] - a[2]
        res[round(t[k], 2)] = (math.cos(a[3]) * dx + math.sin(a[3]) * dy, math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3])), t[j])
    return res


LOADED = [(g, p, data.load(p)) for g, p in BAGS]      # 실제 메시지 형식이 필요한 읽기를 먼저(대체 모듈은 그 뒤에 넣는다)
import icp_harness as H                                  # noqa: E402
allres = []
for group, path, (scans, imu, odom, _) in LOADED:
    t = np.array([s.t for s in scans])
    mv = odom[(np.abs(odom[:, 1]) > 0.02) | (np.abs(odom[:, 2]) > 0.05), 0]
    i = int(np.searchsorted(t, mv[0] - 10)); scans = scans[i:i + MAXN]
    r = {'bag': path.split('/')[-3] if 'bag' in path.split('/')[-2] else path.split('/')[-2], 'group': group, 'scans': len(scans)}
    inc = np.array([s.angle_increment for s in scans]); r['inc_rel_span'] = float((inc.max() - inc.min()) / np.median(inc))
    outs = {}
    for which in ('orig', 'cand'):
        t0 = time.process_time(); n, out, inl = H.run(which, scans); cpu = time.process_time() - t0
        outs[which] = [(o[0], o[1], o[2], o[3]) for o in out]
        v = np.abs(np.array([o[4] for o in out]))
        r[which] = {'published': len(out), 'cpu_ms_per_scan': 1000 * cpu / len(scans), 'v_max': float(v.max()), 'v_gt_0p5': int((v > 0.5).sum())}
        if which == 'cand':
            r[which].update(rejects=dict(n.rejects), reacq=n.reacquisitions)
        else:
            q = np.array([d for d in inl if d > 0]); r['inliers_orig'] = {'min': float(q.min()), 'p01': float(np.percentile(q, 1)), 'p50': float(np.median(q))}
    same = {o[0]: o for o in outs['orig']}; diff = [math.hypot(o[1] - same[o[0]][1], o[2] - same[o[0]][2]) for o in outs['cand'] if o[0] in same]
    r['pose_diff_end_m'] = diff[-1] if diff else None; r['pose_diff_max_m'] = max(diff or [0])
    # 개선식
    o = L.Odom(**L.VARIANTS['p2l_gyro']); prev = None; out = []; t0 = time.process_time()
    for s in scans:
        dg = data.gyro_between(imu, prev, s.t) if prev is not None else None
        q = o.step(s.t, s, dg)
        if q is None:
            continue
        prev = s.t; out.append((s.t, q['x'], q['y'], q['yaw']))
    r['p2l_gyro'] = {'published': len(out), 'cpu_ms_per_scan': 1000 * (time.process_time() - t0) / len(scans)}
    outs['p2l_gyro'] = out
    # 1 s 이동: 바퀴 전진 적분·자이로 회전 적분과의 차이(참값 아님)
    def integ(arr, col, a, b):
        i, j = np.searchsorted(arr[:, 0], (a, b))
        return None if j - i < 5 or np.diff(arr[i:j, 0]).max() > 0.1 else float(np.trapz(arr[i:j, col], arr[i:j, 0]))
    anchors = [s.t for s in scans[2::5]]
    moves = {k: one_s_moves(outs[k], anchors) for k in ('orig', 'cand', 'p2l_gyro')}
    common = set.intersection(*(set(v) for v in moves.values()))       # 세 방식이 모두 낸 같은 창만 비교
    for k in ('orig', 'cand', 'p2l_gyro'):
        d_f, d_a, ratio = [], [], [[], []]
        for ts, (f, a, te) in sorted((x, moves[k][x]) for x in common):
            wf, ga = integ(odom, 1, ts, te), integ(imu, 1, ts, te)
            if wf is None or ga is None:
                continue
            d_f.append(abs(f - wf)); d_a.append(abs(math.atan2(math.sin(a - ga), math.cos(a - ga))))
            if abs(ga) > 0.15: ratio[0].append(a / ga)
            if abs(wf) > 0.05 and abs(ga) < 0.05: ratio[1].append(f / wf)
        r[k].update(windows=len(d_f), d_fwd_p50=float(np.median(d_f)), d_fwd_p95=float(np.percentile(d_f, 95)), d_rot_deg_p95=float(math.degrees(np.percentile(d_a, 95))),
                    turn_ratio=None if len(ratio[0]) < 5 else float(np.median(ratio[0])), straight_ratio=None if len(ratio[1]) < 5 else float(np.median(ratio[1])))
    allres.append(r); print(json.dumps(r, ensure_ascii=False), flush=True)
    json.dump(allres, open(sys.argv[1], 'w'), indent=1, ensure_ascii=False)
