#!/usr/bin/env python3
"""[EKF 분석] 11-19 지연이 기록 쪽인지 로봇 쪽인지: bag 을 sqlite 로 직접 읽는다(읽기 전용).
(1) 토픽별 header stamp→기록 지연과 메시지 손실(stamp 기준 기대 수 대비) (2) 로봇의 Safety Gate 가 남긴 status_json:
    자기 시각(sim_time)→기록 지연, 그 시점의 상태·stale 판정 (3) 같은 시간 창에서 지연이 토픽 사이에 함께 움직이는지.
사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일> <새 결과 파일>"""
import json
import sqlite3
import sys
from collections import Counter
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, str(Path(__file__).parent))
import common as C

RUNS = {n: C.L + '20261119_%s/rosbag/%s' % (n, f) for n, f in (
    ('auto_map_01', 'rosbag_0.db3'), ('auto_map_02', 'rosbag_0.db3'), ('auto_map_full_02', 'rosbag_0.db3'), ('auto_map_full_03', 'rosbag_0.db3'),
    ('auto_map_resumed', 'limo_run_bag_resumed_0.db3'), ('auto_map_full', 'limo_run_bag_0.db3'))}
TOP = ('/odom', '/imu', '/scan', '/odometry/lidar_odom', '/odom_nav2', '/scan_slam', '/stall_detector/status_json')


def main():
    out = Path(sys.argv[1])
    assert not out.exists()
    L = []
    for name, p in RUNS.items():
        c = sqlite3.connect('file:%s?mode=ro&immutable=1' % (C.REPO / p), uri=True)
        meta = {n: (i, t) for i, n, t in c.execute('select id,name,type from topics')}
        S, status = {}, []
        for tn in TOP:
            if tn not in meta:
                continue
            cls = get_message(meta[tn][1])
            a = []
            for ts, raw in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (meta[tn][0],)):
                m = deserialize_message(bytes(raw), cls)
                if tn.endswith('status_json'):
                    j = json.loads(m.data)
                    status.append((ts * 1e-9, j))
                    a.append((j['sim_time'], ts * 1e-9))
                else:
                    a.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, ts * 1e-9))
            S[tn] = np.array(a)
        dur = max(v[:, 1].max() for v in S.values()) - min(v[:, 1].min() for v in S.values())
        L.append('== %s (기록 %.0f s)' % (name, dur))
        for tn, v in S.items():
            if len(v) < 3:
                continue
            h = np.sort(v[:, 0])
            g = np.diff(h)
            nom = np.percentile(g[g > 1e-4], 10)
            expect = (h[-1] - h[0]) / nom + 1
            lag = v[:, 1] - v[:, 0]
            L.append('   %-28s n %6d | stamp 간격 p10 %.3f 최대 %.2f s | 받은 비율(≈) %3.0f%% | 지연 p50 %.3f p99 %.3f' % (
                tn, len(v), nom, g.max(), 100 * min(len(v) / expect, 1.0), np.median(lag), np.percentile(lag, 99)))
        if '/scan' in S and '/odometry/lidar_odom' in S:
            sc = set(np.round(S['/scan'][:, 0], 6))
            io = np.round(S['/odometry/lidar_odom'][:, 0], 6)
            L.append('   ICP 출력 중 같은 stamp 의 /scan 이 기록에 없는 비율 %.0f%% (ICP 는 scan 하나로 만든다 → 그 scan 은 로봇에는 있었다)' % (100 * np.mean([x not in sc for x in io])))
        if status:
            st = Counter(j['state'] for _, j in status)
            last = status[-1][1]
            L.append('   로봇 Safety Gate 상태 표본 %s | failsafe %d, stall %d' % (dict(st), last['failsafe_events'], last['stall_events']))
            drive = [j for _, j in status if abs(j['cmd_vx_in']) >= 0.05]
            if drive:
                L.append('   전진 명령 중 상태 표본 %d: NORMAL %.0f%%, 출력≠0 %.0f%%, wheel_odom_stale %d, est_odom_stale %d' % (
                    len(drive), 100 * np.mean([j['state'] == 'NORMAL' for j in drive]), 100 * np.mean([abs(j['cmd_vx_out']) > 0.01 for j in drive]),
                    sum(j['wheel_odom_stale'] for j in drive), sum(j['est_odom_stale'] for j in drive)))
        if '/odom' in S and '/stall_detector/status_json' in S:
            t0 = S['/odom'][:, 1].min()
            rows = []
            for a in np.arange(0, dur, 10.0):
                cell = []
                for tn in ('/odom', '/imu', '/odometry/lidar_odom', '/stall_detector/status_json'):
                    v = S.get(tn)
                    sel = v[(v[:, 1] >= t0 + a) & (v[:, 1] < t0 + a + 10)] if v is not None else []
                    cell.append(np.median(sel[:, 1] - sel[:, 0]) if len(sel) else np.nan)
                rows.append(cell)
            r = np.array(rows)
            L.append('   10 s 창 지연 중앙값 [odom, imu, icp, gate 상태]: ' + ' '.join('[%s]' % ','.join('%.1f' % x for x in row) for row in r[:12]))
    out.write_text('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
