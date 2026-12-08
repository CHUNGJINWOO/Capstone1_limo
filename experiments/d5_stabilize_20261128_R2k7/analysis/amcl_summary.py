"""amcl_diag_*.jsonl 요약(읽기 전용). 사용: amcl_summary.py <run 폴더> [--table]
회전량 대비 odom yaw 과소평가, AMCL 오차, scan-지도 일치율(추정/GT), 분산 최대값, 기존 임계값 초과 시각을 낸다.
GT·odom은 서로 다른 수신 시각의 값이라 회전 중에는 수 도의 시간 정렬 오차가 섞일 수 있다(정지 구간 값이 가장 정확)."""
import glob, json, math, sys
from pathlib import Path


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


for path in sorted(glob.glob(str(Path(sys.argv[1]) / 'amcl_diag_*.jsonl'))):
    rows = [json.loads(l) for l in open(path)]
    s = [r for r in rows if r['kind'] == 'sample' and r.get('est') and r.get('gt') and r.get('odom')]
    a = [r for r in rows if r['kind'] == 'amcl']
    if not s:
        print(json.dumps({'file': Path(path).name, 'samples': 0}))
        continue
    t0 = s[0]['wall']
    gt_rot = odom_rot = path_len = 0.0
    for p, c in zip(s, s[1:]):
        gt_rot += abs(wrap(c['gt'][2] - p['gt'][2]))
        odom_rot += abs(wrap(c['odom'][2] - p['odom'][2]))
        path_len += math.hypot(c['gt'][0] - p['gt'][0], c['gt'][1] - p['gt'][1])
    moving = [r for r, p in zip(s[1:], s) if math.hypot(r['gt'][0] - p['gt'][0], r['gt'][1] - p['gt'][1]) > 0.005 or abs(wrap(r['gt'][2] - p['gt'][2])) > 0.01]
    err_xy = [math.hypot(r['est'][0] - r['gt_map'][0], r['est'][1] - r['gt_map'][1]) for r in s]
    err_yaw = [math.degrees(wrap(r['est'][2] - r['gt_map'][2])) for r in s]
    odo_err = [math.degrees(wrap(r['odom'][2] - r['gt'][2])) for r in s]
    m_est = [r['match_est'] for r in s if r.get('match_est') is not None]
    m_gt = [r['match_gt'] for r in s if r.get('match_gt') is not None]
    over = lambda lim: next((round(r['wall'] - t0, 1) for r in a if r['wall'] >= t0 and r['var'][2] > lim), None)
    print(json.dumps({'file': Path(path).name, 'samples': len(s), 'moving_samples': len(moving),
                      'gt_path_m': round(path_len, 2), 'gt_rotation_deg': round(math.degrees(gt_rot), 1), 'odom_rotation_deg': round(math.degrees(odom_rot), 1),
                      'odom_rotation_ratio': round(odom_rot / gt_rot, 3) if gt_rot > 0.5 else None,
                      'odom_yaw_err_deg_max': round(max(map(abs, odo_err)), 1), 'odom_yaw_err_deg_final': round(odo_err[-1], 1),
                      'amcl_xy_err_m_max': round(max(err_xy), 3), 'amcl_yaw_err_deg_max': round(max(map(abs, err_yaw)), 1),
                      'amcl_yaw_err_deg_final': round(err_yaw[-1], 1), 'match_est_min': min(m_est), 'match_gt_min': min(m_gt),
                      'match_est_final': m_est[-1], 'match_gt_final': m_gt[-1],
                      'var_yaw_max': max((r['var'][2] for r in a), default=None), 'var_xy_max': max((max(r['var'][:2]) for r in a), default=None),
                      't_var_yaw_over_0.20': over(0.20), 't_var_yaw_over_0.30': over(0.30)}, ensure_ascii=False))
