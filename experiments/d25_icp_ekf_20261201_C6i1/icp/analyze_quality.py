"""품질 지표가 프레임 전진 오차를 얼마나 가려내는가(합성, 참값). 사용: python3 -s -B analyze_quality.py runs/synth_r1
지표(모두 '낮을수록 나쁨'으로 방향을 맞춤): 단순 전방 정보 hxx_tt, 2x2 병진 역행렬 fwd_tt, 3x3에서 회전 소거 fwd_se2, 잔차 p90, inlier 비율.
오차 큼 = |프레임 전진 오차| > 0.007 m(10 Hz에서 0.07 m/s). sig_fwd = 잔차 분산 × (정보 역행렬)의 표준편차: NEES 중앙값이 1 근처면 공분산으로 쓸 만하고 크면 과신."""
import json, sys
from pathlib import Path
import numpy as np

res = json.load(open(Path(sys.argv[1]) / 'result.json'))


def auc(score, y):
    """score가 낮을수록 y=1일 확률이 높은 정도."""
    if y.sum() == 0 or y.sum() == len(y):
        return float('nan')
    order = np.argsort(-score, kind='stable'); rank = np.empty(len(score)); rank[order] = np.arange(1, len(score) + 1)
    n1 = y.sum(); n0 = len(y) - n1
    return float((rank[y].sum() - n1 * (n1 + 1) / 2) / (n1 * n0))


for v in ('base', 'p2l', 'combo'):
    rows = []
    for name, s in res.items():
        for seed, o in s.items():
            for ex, ey, ea, q in o[v]['frames']:
                if q:
                    rows.append((name, ex, ey, ea, q))
    e = np.abs([r[1] for r in rows]); y = e > 0.007
    names = np.array([r[0] for r in rows])
    print('\n== %s 프레임 %d, 전진 오차>7mm %.1f%%' % (v, len(rows), 100 * y.mean()))
    for k, sign in (('hxx_tt', 1), ('fwd_tt', 1), ('fwd_se2', 1), ('lmin_tt', 1), ('lmin_se2', 1), ('res_p90', -1), ('res_med', -1), ('ratio', 1)):
        s = sign * np.array([r[4][k] for r in rows])
        sub = {g: auc(s[np.isin(names, ns)], y[np.isin(names, ns)]) for g, ns in (
            ('전체', list(res)), ('복도·긴벽', [n for n in res if n.startswith(('corr', 'longwall'))]), ('방', [n for n in res if n.startswith('room')]))}
        print('  %-9s AUC ' % k + ' '.join('%s %.3f' % (g, a) for g, a in sub.items()))
    # 보정 정도
    sig = np.array([r[4]['sig_fwd'] for r in rows]); nees = (np.array([r[1] for r in rows]) / np.maximum(sig, 1e-9)) ** 2
    for g, ns in (('복도·긴벽', [n for n in res if n.startswith(('corr', 'longwall'))]), ('방', [n for n in res if n.startswith('room')])):
        m = np.isin(names, ns)
        print('  [%s] sig_fwd 중앙 %.5f m | |오차| 중앙 %.5f | NEES 중앙 %.1f p90 %.0f (1차원 정상 중앙 0.45, p90 2.7)' % (g, np.median(sig[m]), np.median(e[m]), np.median(nees[m]), np.percentile(nees[m], 90)))
    # 문턱 후보: 방의 정상 프레임 2 % 이하만 불확실로 하는 값에서 복도 직진의 검출률
    for k in ('hxx_tt', 'fwd_tt', 'fwd_se2'):
        val = np.array([r[4][k] for r in rows])
        th = np.percentile(val[np.isin(names, ['room_straight', 'room_spin', 'room_arc', 'room_stopgo', 'room_still'])], 2.0)
        print('  %s 문턱(방 정상 2%%)=%.4g → 표시율: ' % (k, th) + ' '.join('%s %.0f%%' % (n, 100 * np.mean(val[names == n] < th)) for n in ('corr_straight', 'longwall_straight', 'corr_doors', 'corr_spin', 'room_person_alongside')))
