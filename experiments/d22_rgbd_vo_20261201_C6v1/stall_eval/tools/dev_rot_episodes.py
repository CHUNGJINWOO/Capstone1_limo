#!/usr/bin/env python3
"""[12-01] 개발 기록: '같은 부호 |명령 wz|≥0.2 가 1.5 s 이어지고 자이로 평균(명령 방향) < 0.3×명령 평균' 인 구간을 근사 계산하고
각 구간의 바퀴·LiDAR 회전을 같이 적는다(후보 코드 실행 아님, /cmd_vel_raw 가 있는 기록은 그것을 사용). 읽기 전용.
사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일>"""
import sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import dev_signals as S


def one(path):
    d = S.read(path)
    o, i, l = d['/odom'], d['/imu'], d['/odometry/lidar_odom']
    name, c = next(((t, d[t]) for t in ('/cmd_vel_raw', '/cmd_vel') if len(d[t])), (None, None))
    if c is None or not len(i):
        return path, name, 0.0, []
    since, sign, eps, cur, rot_s = None, 0, [], None, 0.0
    prev = None
    for t in np.arange(c[0, 0], c[-1, 0], 0.05):
        k = np.searchsorted(c[:, 0], t, side='right') - 1
        w = c[k, 2] if t - c[k, 0] <= 0.25 else 0.0
        s = 0 if abs(w) < 0.2 else (1 if w > 0 else -1)
        if s != sign:
            sign, since = s, t
        if not s or t - since < 1.5:
            cur = None
            continue
        rot_s += 0.05
        I, C = S.seg(i, t - 1.5, t), S.seg(c, t - 1.5, t)
        if len(I) < 10 or I[-1, 0] - I[0, 0] < 1.2:
            continue
        g, m = np.mean(I[:, 1]) * s, np.mean(np.abs(C[:, 2]))
        if g < 0.3 * m:
            W, P = S.seg(o, t - 1.5, t), S.seg(l, t - 1.5, t)
            lw = np.diff(np.unwrap(P[:, 3])).sum() / (P[-1, 0] - P[0, 0]) * s if len(P) > 5 else np.nan
            row = (m, g, np.mean(W[:, 2]) * s if len(W) else np.nan, lw, np.mean(np.abs(W[:, 1])) if len(W) else np.nan, np.mean(np.abs(C[:, 1])))
            if cur is None:
                cur = [t, t, []]
                eps.append(cur)
            cur[1] = t
            cur[2].append(row)
        else:
            cur = None
    out = [(round(e[0] - c[0, 0], 1), round(e[1] - e[0], 2)) + tuple(np.round(np.nanmean(np.array(e[2]), 0), 3).tolist()) for e in eps]
    return path, name, rot_s, out


if __name__ == '__main__':
    with Pool(6) as p:
        res = p.map(one, S.DEV, chunksize=1)
    print('열: 시작s, 지속s, 명령|wz|, 자이로(명령방향), 바퀴wz(명령방향), LiDAR yaw율(명령방향), 바퀴|vx|, 명령|vx|')
    print('회전 명령 1.5 s 이상 지속 뒤의 평가 시간 합[s]: %.1f' % sum(r[2] for r in res))
    for path, name, rs, eps in res:
        if rs or eps:
            print(path[-45:], name, '평가 %.1f s' % rs, '구간', len(eps))
            for e in eps:
                print('   ', e)
