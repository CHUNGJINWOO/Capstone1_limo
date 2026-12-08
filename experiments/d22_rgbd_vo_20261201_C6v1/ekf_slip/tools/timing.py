#!/usr/bin/env python3
"""[EKF 분석] 주행 기록의 시각: (1) header stamp → bag 수신 지연, 0.5 s 한도 초과·stamp 역행 (2) 바퀴↔ICP vx, 자이로↔ICP wz 의 상호상관 시간차.
수신 시각은 기록 장치 기준이라 노드가 본 지연과 다를 수 있다. 읽기 전용.
사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일> <새 결과 파일>"""
import sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import common as C


def xlag(a, ac, b, bc, active):
    """a 대비 b 가 늦은 시간[s](+), 10 ms 격자, ±0.6 s. header stamp 축. 움직임이 있는 10 s 창마다."""
    out = []
    t = max(a[0, 0], b[0, 0])
    while t + 10 < min(a[-1, 0], b[-1, 0]):
        g = np.arange(t, t + 10, 0.01)
        t += 10
        x, y = np.interp(g, a[:, 0], a[:, ac]), np.interp(g, b[:, 0], b[:, bc])
        if np.std(x) < active:
            continue
        lags = np.arange(-60, 61)
        c = [np.corrcoef(x[60:-60], np.roll(y, -k)[60:-60])[0, 1] for k in lags]
        k = int(np.nanargmax(c))
        if c[k] > 0.6:
            out.append(lags[k] * 0.01)
    return out


def one(p):
    d = C.read(p)
    res = {}
    for k in ('wheel', 'imu', 'icp', 'info'):
        if k in d:
            v = d[k]
            lag = v[:, 1] - v[:, 0]
            order = v[np.argsort(v[:, 1], kind='stable'), 0]
            res[k] = (lag, int(np.sum(np.diff(order) <= 0)))
    xl = {}
    if 'wheel' in d and 'icp' in d:
        xl['wheel->icp vx'] = xlag(d['wheel'], 2, d['icp'], 2, 0.03)
    if 'imu' in d and 'icp' in d:
        xl['gyro->icp wz'] = xlag(d['imu'], 2, d['icp'], 4, 0.08)
    return p, res, xl


if __name__ == '__main__':
    out = Path(sys.argv[1])
    assert not out.exists()
    paths = C.DEV_DRIVE + C.HELD_DRIVE + [C.L + '20261119_auto_map_full_03/rosbag/rosbag_0.db3']
    with Pool(8) as pool:
        res = pool.map(one, paths, chunksize=1)
    L = ['기록별 지연 p50/p99/최대 [s], 0.5 s 초과 비율, stamp 역행·중복 수']
    allx = {}
    for p, r, xl in res:
        L.append(p.split('/')[-3][-30:])
        for k, (lag, back) in r.items():
            L.append('   %-5s %.3f / %.3f / %.3f | >0.5s %5.1f%% | 역행 %d' % (k, np.median(lag), np.percentile(lag, 99), lag.max(), 100 * np.mean(lag > 0.5), back))
        for k, v in xl.items():
            allx.setdefault(k, []).extend(v)
    for k, v in allx.items():
        v = np.array(v)
        L.append('상호상관 %s: 창 %d, p25 %.2f p50 %.2f p75 %.2f s (+ 는 ICP 가 늦음)' % (k, len(v), *np.percentile(v, [25, 50, 75])) if len(v) else k + ': 창 없음')
    out.write_text('\n'.join(L) + '\n')
    print('\n'.join(L))
