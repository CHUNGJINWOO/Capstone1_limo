#!/usr/bin/env python3
"""[Claude-04] feeder 결과 요약. 합성: 구간별 참값·ICP(F4) 입력·출력(/odom_nav2)의 이동과 끊김. bag: 참값 없이 정지·직진·회전 구간 비교.
사용: python3 analyze.py <result.json> [...]"""
import json, math, sys
from pathlib import Path

import numpy as np

wrap = lambda a: math.atan2(math.sin(a), math.cos(a))


def delta(a, b):
    """자세 (x,y,yaw) a→b의 이동 [a 좌표계]와 회전."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2]))


def fmt(d):
    return '%6.3f m %6.1f°' % (math.hypot(d[0], d[1]), math.degrees(d[2]))


for path in map(Path, sys.argv[1:]):
    r = json.loads(path.read_text())
    o = np.array(r['out'], float) if r['out'] else np.empty((0, 7))
    print('== %s  출력 %d개, odom TF %d개, /tf 발행 노드 %s, tf_fault %s' % (path.parent.name, len(o), len(r['tf']), r['tf_writers'], r['fault'] or '없음'))
    gaps = [(round(a, 2), round(b - a, 2)) for a, b in zip(o[:-1, 0], o[1:, 0]) if b - a > 0.3] if len(o) > 1 else []
    if len(o) > 1:
        step = np.hypot(np.diff(o[:, 2]), np.diff(o[:, 3]))
        ys = np.abs(np.angle(np.exp(1j * np.diff(o[:, 4]))))
        print('   출력 간격 p50 %.3f s, 0.3 s 초과 끊김 %d회 %s, 연속 표본 최대 변화 %.3f m %.1f°' % (np.median(np.diff(o[:, 0])), len(gaps), gaps[:12], step.max(), math.degrees(ys.max())))
    blocks = [(round(t, 1), k[0]) for t, k in r['state']]
    hard = sorted({b for _, ks in blocks for b in ks if b != 'OFFLINE_PROFILE_NO_MOTION'})
    print('   중앙 상태에 나타난 차단 사유:', hard)
    print('   ingress 계수:', {k: v for k, v in r.get('counts', {}).items() if 'EKF' in k or 'ekf' in k or k in ('odom_out', 'tf_out', 'icp_to_ekf', 'tf_edge_held_for_ekf')})
    if 'adapter_counts' in r:
        print('   어댑터 계수:', r['adapter_counts'])
        print('   어댑터 상태 변화(처음 14):', [(round(t, 1), k[0], k[1], 'degen' if k[2] else '') for t, k in r['health']][:14])
    if r.get('bounds'):
        print('   %-22s %-17s %-17s %-17s %s' % ('구간', '참값', 'ICP(F4) 입력', '출력', '출력 수 / 구간 안 최장 공백'))
        prev_truth, prev_icp = (0, 0, 0), (0, 0, 0)
        for b in r['bounds']:
            inside = o[(o[:, 0] >= b['t0']) & (o[:, 0] < b['t1'])]
            before = o[o[:, 0] < b['t0']]
            upto = o[o[:, 0] < b['t1']]
            out_s = '      -         '
            if len(upto):
                a = before[-1] if len(before) else (inside[0] if len(inside) else upto[-1])
                out_s = fmt(delta((a[2], a[3], a[4]), (upto[-1][2], upto[-1][3], upto[-1][4])))
            edges = np.concatenate([[b['t0']], inside[:, 0], [b['t1']]])
            print('   %-22s %-17s %-17s %-17s %4d / %.2f s' % (b['name'], fmt(delta(prev_truth, b['truth'])), fmt(delta(prev_icp, b['icp'])), out_s, len(inside), np.diff(edges).max()))
            prev_truth, prev_icp = b['truth'], b['icp']
        continue
    icp = np.array(r['in']['icp'], float)
    wheel = np.array(r['in']['wheel'], float)
    gyro = np.array(r['in']['gyro'], float)
    if not len(o) or not len(wheel) or not len(gyro):
        print('   비교 불가(출력·바퀴·IMU 중 없음)')
        continue
    grid = np.arange(max(o[0, 1], icp[0, 0]) + 0.5, min(o[-1, 1], icp[-1, 0]) - 0.5, 0.1)
    col = lambda a, i: np.interp(grid, a[:, 0], a[:, i])
    wv = np.array([wheel[(wheel[:, 0] > t - 0.2) & (wheel[:, 0] <= t), 1].mean() if ((wheel[:, 0] > t - 0.2) & (wheel[:, 0] <= t)).any() else np.nan for t in grid])
    ww = np.array([np.abs(wheel[(wheel[:, 0] > t - 0.2) & (wheel[:, 0] <= t), 2]).max() if ((wheel[:, 0] > t - 0.2) & (wheel[:, 0] <= t)).any() else np.nan for t in grid])
    gz = np.array([gyro[(gyro[:, 0] > t - 0.1) & (gyro[:, 0] <= t), 1].mean() if ((gyro[:, 0] > t - 0.1) & (gyro[:, 0] <= t)).any() else np.nan for t in grid])
    out_o = o[np.argsort(o[:, 1])]
    ex, ey, eyaw = np.interp(grid, out_o[:, 1], out_o[:, 2]), np.interp(grid, out_o[:, 1], out_o[:, 3]), np.interp(grid, out_o[:, 1], np.unwrap(out_o[:, 4]))
    ix, iy, iyaw = col(icp, 1), col(icp, 2), np.interp(grid, icp[:, 0], np.unwrap(icp[:, 3]))
    covered = np.array([(np.abs(out_o[:, 1] - t) < 0.15).any() for t in grid])
    kinds = {'정지': (np.abs(wv) < 1e-3) & (ww < 1e-3), '직진': (np.abs(wv) > 0.04) & (np.abs(gz) < 0.05), '회전': np.abs(gz) > 0.15}
    print('   전체: 경로 출력 %.2f m · F4 %.2f m · 바퀴 %.2f m | 누적 방향 출력 %.1f° · F4 %.1f° · 자이로 %.1f° | 출력이 있는 시간 %.1f %%'
          % (np.hypot(np.diff(ex), np.diff(ey))[covered[1:]].sum(), np.hypot(np.diff(ix), np.diff(iy))[covered[1:]].sum(), np.nansum(np.abs(wv)[1:][covered[1:]]) * 0.1,
             math.degrees(eyaw[-1] - eyaw[0]), math.degrees(iyaw[-1] - iyaw[0]), math.degrees(np.nansum(gz) * 0.1), 100 * covered.mean()))
    for name, mask in kinds.items():
        mask = mask & covered
        runs, i = [], 0
        need = 20 if name != '회전' else 10
        while i < len(grid):
            if mask[i]:
                j = i
                while j + 1 < len(grid) and mask[j + 1]:
                    j += 1
                if j - i >= need:
                    runs.append((i, j))
                i = j + 1
            else:
                i += 1
        if not runs:
            print('   %s: 구간 없음' % name)
            continue
        ed = [math.hypot(ex[j] - ex[i], ey[j] - ey[i]) for i, j in runs]
        idd = [math.hypot(ix[j] - ix[i], iy[j] - iy[i]) for i, j in runs]
        wd = [np.nansum(wv[i:j]) * 0.1 for i, j in runs]
        eyy = [math.degrees(eyaw[j] - eyaw[i]) for i, j in runs]
        iyy = [math.degrees(iyaw[j] - iyaw[i]) for i, j in runs]
        gyy = [math.degrees(np.nansum(gz[i:j]) * 0.1) for i, j in runs]
        if name == '정지':
            print('   정지 %d구간 %.0f s: 순이동 최대 출력 %.4f m / F4 %.4f m · 방향 변화 최대 출력 %.2f° / F4 %.2f°'
                  % (len(runs), sum(j - i for i, j in runs) / 10, max(ed), max(idd), max(map(abs, eyy)), max(map(abs, iyy))))
        elif name == '직진':
            print('   직진 %d구간: 순이동 합 출력 %.2f · F4 %.2f · 바퀴 %.2f m | 구간별 |출력−F4| p50 %.3f 최대 %.3f m'
                  % (len(runs), sum(ed), sum(idd), sum(np.abs(wd)), np.median(np.abs(np.subtract(ed, idd))), max(np.abs(np.subtract(ed, idd)))))
        else:
            de, di = np.abs(np.subtract(eyy, gyy)), np.abs(np.subtract(iyy, gyy))
            print('   회전 %d구간: 방향 변화 합 |출력| %.0f° · |F4| %.0f° · |자이로| %.0f° | 구간별 자이로와의 차 p50/최대 출력 %.1f/%.1f° · F4 %.1f/%.1f°'
                  % (len(runs), sum(map(abs, eyy)), sum(map(abs, iyy)), sum(map(abs, gyy)), np.median(de), de.max(), np.median(di), di.max()))
