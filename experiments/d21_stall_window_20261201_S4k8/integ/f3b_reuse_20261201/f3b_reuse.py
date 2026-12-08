"""[12-01] PLAN.md: 기존 F3b 슬립 게이트(전방 거리 변화율)를 STALL의 추가 근거로 다시 쓸 수 있는지 실차 기록에서 본다.

rosbag 읽기 전용, ROS 통신 없음(노드 메서드를 직접 부른다). 어떤 제어에도 연결하지 않는다. 값은 조정하지 않는다.
사용(전용 netns, ROS source): python3 -s -B f3b_reuse.py <d15 integ> <F3b 소스> --f5 <bag>... --held <bag>... --dev <bag>...
"""
import argparse
import hashlib
import importlib.util
import sys
from pathlib import Path

import numpy as np
import rclpy

ap = argparse.ArgumentParser()
ap.add_argument('integ')
ap.add_argument('f3b')
for name in ('f5', 'held', 'dev'):
    ap.add_argument('--' + name, nargs='*', default=[])
ARGS = ap.parse_args()
sys.path.insert(0, str(Path(ARGS.integ) / 'field'))
sys.path.insert(0, str(Path(ARGS.integ) / 'stall_window_20261201'))
import eval_window as E  # noqa: E402
import stall_site_check as S  # noqa: E402

spec = importlib.util.spec_from_file_location('comp', ARGS.f3b)
COMP = importlib.util.module_from_spec(spec)
spec.loader.exec_module(COMP)

DRIVE = 0.14
VARIANTS = ('A 기존', 'B 창0.8', 'C F3b', 'D 기존|F3b', 'E 창|F3b')


def read_bag(path):
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu, LaserScan
    types = {'/odometry/lidar_odom': Odometry, '/odom': Odometry, '/scan': LaserScan, '/imu': Imu}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    data = {k: [] for k in types}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        data[topic].append(deserialize_message(raw, types[topic]))
    return data


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def series(path, assume_drive):
    """LiDAR odom 시각마다 다섯 조건과 F3b 사유. assume_drive=True면 바퀴 0.14로 가정(정지 기록의 걸림 가정)."""
    data = read_bag(path)
    track = sorted((stamp(m), m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x) for m in data['/odometry/lidar_odom'])
    wheel = sorted((stamp(m), m.twist.twist.linear.x, m.twist.twist.angular.z) for m in data['/odom'])
    if len(track) < 100:
        return None
    base = [v for _, v in E.speeds(track, None)]
    windowed = [v for _, v in E.speeds(track, ('min', 0.8))]
    events = sorted([(stamp(m), 0, m) for m in data['/scan']] + [(stamp(m), 1, m) for m in data['/imu']], key=lambda e: e[:2])
    wt = np.array([w[0] for w in wheel])
    node = COMP.ComplementaryFilterNode()
    k, rows = 0, []
    for i, (t, *_rest) in enumerate(track):
        while k < len(events) and events[k][0] <= t:
            (node.on_scan if events[k][1] == 0 else node.on_imu)(events[k][2])
            k += 1
        if wheel:
            j = min(int(np.searchsorted(wt, t)), len(wheel) - 1)
            fresh, vx_real, wz = abs(wt[j] - t) <= 0.3, wheel[j][1], wheel[j][2]
        else:
            fresh, vx_real, wz = False, 0.0, 0.0
        still = (not wheel) or (fresh and abs(vx_real) < 0.005 and abs(wz) < 0.01)
        moving = bool(wheel) and fresh and abs(vx_real) >= 0.06
        vx = DRIVE if assume_drive else vx_real
        c = node.compute_slip_gate_scale(t, vx, node.imu_wz) == 0.0
        hist = node.scan_history
        enough = len(hist) >= 3 and hist[-1][0] - hist[0][0] >= 0.15 and t - hist[-1][0] <= 0.35
        near = hist[-1][1 if vx >= 0 else 2] < 4.5 and hist[0][1 if vx >= 0 else 2] < 4.5 if hist else False
        contact = vx > 0 and node.latest_front_min < node.contact_range_thresh
        why = 'contact' if c and contact else 'range_rate' if c else \
            'not_judged' if not (enough and near and abs(node.imu_wz) < 0.25) else 'moving_seen'
        a, b = base[i] < S.STALL_SPEED, windowed[i] < S.STALL_SPEED
        rows.append({'t': t, 'still': still, 'moving': moving, 'why': why, 'cond': (a, b, c, a or c, b or c)})
    node.destroy_node()
    return {'rows': rows, 'imu': len(data['/imu']), 'wheel': len(wheel)}


def segments(rows, key):
    cur = []
    for r in rows:
        if r[key] and (not cur or r['t'] - cur[-1]['t'] <= 0.45):
            cur.append(r)
        else:
            if len(cur) > 1:
                yield cur
            cur = [r] if r[key] else []
    if len(cur) > 1:
        yield cur


def stall_report(label, paths):
    delays, why, n, no_imu = [[] for _ in VARIANTS], {}, 0, 0
    for path in paths:
        got = series(path, assume_drive=True)
        if got is None:
            print('  SKIP(LiDAR odom 부족)', path)
            continue
        no_imu += got['imu'] == 0
        for seg in segments(got['rows'], 'still'):
            for i in range(len(VARIANTS)):
                delays[i] += S.detection_delays([(r['t'], 0.0 if r['cond'][i] else 1.0) for r in seg])
            for r in seg:
                why[r['why']] = why.get(r['why'], 0) + 1
                n += 1
    print('[걸림 가정 · %s] 기록 %d(IMU 없음 %d) 표본 %d' % (label, len(paths), no_imu, n))
    for name, d in zip(VARIANTS, delays):
        hit = np.array([x for x in d if x is not None])
        print('  %-10s | 시작점 %6d | 5 s 미확정 %5.1f%% | 지연 p50/p95 %s' % (
            name, len(d), 100 * (1 - len(hit) / max(len(d), 1)),
            '%.2f/%.2f' % (np.median(hit), np.percentile(hit, 95)) if hit.size else '-'))
    print('  F3b 사유 비율: ' + ', '.join('%s %.1f%%' % (k, 100 * v / max(n, 1)) for k, v in sorted(why.items())))


def moving_report(label, paths):
    stats = [[0, 0, 0, 0.0] for _ in VARIANTS]           # 표본, 조건 참, 1.5 s 지속 횟수, 최장
    why, total, seconds, per_bag = {}, 0, 0.0, []
    for path in paths:
        got = series(path, assume_drive=False)
        if got is None or not got['wheel']:
            continue
        counts = [0] * len(VARIANTS)
        for seg in segments(got['rows'], 'moving'):
            seconds += seg[-1]['t'] - seg[0]['t']
            for r in seg:
                why[r['why']] = why.get(r['why'], 0) + 1
                total += 1
            for i in range(len(VARIANTS)):
                start, counted = None, False
                for r in seg:
                    stats[i][0] += 1
                    if r['cond'][i]:
                        stats[i][1] += 1
                        start = r['t'] if start is None else start
                        stats[i][3] = max(stats[i][3], r['t'] - start)
                        if r['t'] - start >= S.CONFIRM_S and not counted:
                            stats[i][2] += 1
                            counts[i] += 1
                            counted = True
                    else:
                        start, counted = None, False
        if any(counts):
            per_bag.append((Path(path).parent.name, counts))
    print('[정상 이동 · %s] 바퀴 |vx|>=0.06 %.0f s' % (label, seconds))
    for name, (n, true, events, longest) in zip(VARIANTS, stats):
        print('  %-10s | 조건 참 %5.1f%% | 1.5 s 지속(오작동 후보) %3d | 최장 %.2f s' % (name, 100 * true / max(n, 1), events, longest))
    print('  F3b 사유 비율: ' + ', '.join('%s %.1f%%' % (k, 100 * v / max(total, 1)) for k, v in sorted(why.items())))
    for name, counts in per_bag:
        print('    기록 %s: %s' % (name, counts))


def main():
    print('F3b sha256', hashlib.sha256(Path(ARGS.f3b).read_bytes()).hexdigest()[:16])
    rclpy.init()
    stall_report('11-30 F5(창 0.8을 고를 때 본 기록)', ARGS.f5)
    stall_report('분리 평가 10개', ARGS.held)
    moving_report('분리 평가', ARGS.held)
    moving_report('개발 이동 기록', ARGS.dev)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
