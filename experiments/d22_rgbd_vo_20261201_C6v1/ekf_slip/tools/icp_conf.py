#!/usr/bin/env python3
"""[EKF 분석] 개발 주행 기록에서 'ICP 가 바퀴보다 크게 작은 표본'(앞 0.6 s 평균 초과 > 0.08 m/s)이 어떤 지표와 함께 나타나는가.
참값이 없어 초과가 ICP 실패인지 미끄러짐인지는 모른다. 지표: 회전(|자이로|), ICP inlier·오차(로봇 Safety Gate status_json), 전방 정보, ICP 흔들림.
분리 기록(auto_map_full, run_021)은 읽지 않는다. 사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일> <새 결과 파일>"""
import json
import sqlite3
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).parent))
import common as C

W, TH = 0.6, 0.08


def status(p):
    c = sqlite3.connect('file:%s?mode=ro&immutable=1' % (C.REPO / p), uri=True)
    t = c.execute("select id from topics where name='/stall_detector/status_json'").fetchone()
    if not t:
        return np.empty((0, 3))
    out = []
    for (raw,) in c.execute('select data from messages where topic_id=?', t):
        j = json.loads(deserialize_message(bytes(raw), String).data)
        if 'icp_inliers' in j:
            out.append((j['sim_time'], j['icp_inliers'], j['icp_error_m']))
    return np.array(sorted(out)) if out else np.empty((0, 3))


def one(p):
    d, s = C.read(p), status(p)
    w, icp, imu, info = d['wheel'], d['icp'], d['imu'], d['info']
    infos = dict(zip(np.round(info[:, 0], 6), info[:, 2]))
    rows = []
    for x in icp:
        h = x[0]
        a = w[(w[:, 0] > h - W) & (w[:, 0] <= h + 0.02), 2]
        b = icp[(icp[:, 0] > h - W) & (icp[:, 0] <= h + 1e-6), 2]
        g = imu[(imu[:, 0] > h - W) & (imu[:, 0] <= h + 0.02), 2]
        if len(a) < 5 or len(b) < 4 or len(g) < 10 or abs(a.mean()) < 0.05:
            continue
        i = infos.get(round(h, 6), np.nan)
        if np.isfinite(i) and i < C.core.LOW_FORWARD_INFO:
            continue
        k = np.searchsorted(s[:, 0], h + 0.15) - 1 if len(s) else -1
        inl, err = (s[k, 1], s[k, 2]) if k >= 0 and h - s[k, 0] < 0.3 else (np.nan, np.nan)
        rows.append((abs(a.mean()) - abs(b.mean()) > TH, abs(g.mean()), inl, err, i, float(np.std(np.diff(b))) if len(b) > 2 else np.nan))
    return p, rows


def main():
    out = Path(sys.argv[1])
    assert not out.exists()
    with Pool(8) as pool:
        res = pool.map(one, C.DEV_DRIVE, chunksize=1)
    r = np.array([x for _, rr in res for x in rr], float)
    bad = r[:, 0] > 0
    L = ['표본 %d, 초과(>%.2f) %.1f%%' % (len(r), TH, 100 * bad.mean())]
    for col, name, cuts in ((1, '|자이로| 평균 [rad/s]', (0.1, 0.2, 0.3)), (2, 'ICP inlier(Gate 기록)', (150, 200, 250)), (3, 'ICP 오차 m', (0.02, 0.03, 0.05)),
                            (4, '전방 정보', (0.03, 0.1, 0.3)), (5, 'ICP vx 차분 흔들림', (0.01, 0.02, 0.04))):
        v = r[:, col]
        ok = np.isfinite(v)
        edges = (-np.inf,) + cuts + (np.inf,)
        cells = []
        for lo, hi in zip(edges, edges[1:]):
            sel = ok & (v >= lo) & (v < hi)
            cells.append('[%s,%s) n=%d 초과 %.1f%%' % (lo, hi, sel.sum(), 100 * bad[sel].mean() if sel.sum() else float('nan')))
        # 순위 기반 AUC
        o = np.argsort(v[ok], kind='mergesort')
        rank = np.empty(len(o)); rank[o] = np.arange(1, len(o) + 1)
        y = bad[ok]
        auc = (rank[y].sum() - y.sum() * (y.sum() + 1) / 2) / max(y.sum() * (~y).sum(), 1) if y.any() else float('nan')
        L.append('%s (자료 %d, AUC %.2f)\n   %s' % (name, ok.sum(), auc, '\n   '.join(cells)))
    for p, rr in res:
        a = np.array(rr, float)
        if len(a):
            L.append('   %-32s n %4d 초과 %.1f%% inlier 자료 %d' % (p.split('/')[-3][-32:], len(a), 100 * a[:, 0].mean(), np.isfinite(a[:, 2]).sum()))
    out.write_text('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
