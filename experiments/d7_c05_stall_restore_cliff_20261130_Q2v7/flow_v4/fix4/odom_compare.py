#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 두 odometry(주: /odometry/lidar_odom, 비교: /odometry/f4_odom)와 참값의 회전·위치 비교(읽기만).

판정 계획은 docs/EST_RUN_PLAN_20261130.md에 실행 전에 고정했다. 이 도구는 합격을 정하지 않고 수치를 낸다.
[시각·좌표] 모두 모의 시계의 header.stamp(측정 시각)를 쓴다 → 수신 지연 보정이 필요 없고 두 추정에 같은 방식이다.
  /ground_truth/odom은 출발점 기준(odom과 같은 시작), 단위 m·rad. 방향은 시작 값을 뺀 누적(언랩) 값.
[회전 구간] 참값 각속도 > 0.08 rad/s(0.2 s 창), 1 s 이내 간격은 합침, 참값 회전 20° 이상. 각 구간의 회전비 =
  (구간 끝+1 s까지의 추정 방향 변화) / (같은 구간의 참값 방향 변화). 비 1이 정확.
[보류 조건] 참값 또는 어느 한 추정 토픽 없음, 구간 3개 미만, 구간 안 추정 표본 간격 > 0.5 s → UNCERTAIN.
사용: odom_compare.py <bag_edge 디렉터리> [--central <bag_central>] (ROS 메시지 해석용 import만, 노드 없음)
"""
import bisect
import glob
import json
import math
import sqlite3
import sys
from pathlib import Path
from urllib.parse import quote

RATE_ON, MERGE_S, MIN_TURN_DEG, MIN_TURNS, MAX_GAP_S = 0.08, 1.0, 20.0, 3, 0.5
TOPICS = {'primary': '/odometry/lidar_odom', 'f4_shadow': '/odometry/f4_odom', 'truth': '/ground_truth/odom'}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def unwrap(series):
    """[(t, x, y, yaw)] → 같은 형식, yaw를 연속값으로. 같은 시각·역순 표본은 버린다."""
    out = []
    for t, x, y, yaw in sorted(series):
        if out and t <= out[-1][0]:
            continue
        out.append((t, x, y, yaw if not out else out[-1][3] + wrap(yaw - out[-1][3])))
    return out


def at(series, times, t, k):
    i = bisect.bisect_left(times, t)
    if i <= 0:
        return series[0][k]
    if i >= len(series):
        return series[-1][k]
    a = (t - times[i - 1]) / (times[i] - times[i - 1])
    return series[i - 1][k] + a * (series[i][k] - series[i - 1][k])


def turns(truth):
    t = [r[0] for r in truth]
    spans, x, step = [], t[0], 0.2
    while x + step <= t[-1]:
        if abs(at(truth, t, x + step, 3) - at(truth, t, x, 3)) / step > RATE_ON:
            if spans and x - spans[-1][1] <= MERGE_S:
                spans[-1][1] = x + step
            else:
                spans.append([x, x + step])
        x += step
    return [(a, b) for a, b in spans if abs(math.degrees(at(truth, t, b, 3) - at(truth, t, a, 3))) >= MIN_TURN_DEG]


def compare(data):
    """{'truth': [...], 'primary': [...], 'f4_shadow': [...]} → 결과 dict(ROS 없음)."""
    out = {'status': 'COMPARED', 'reasons': [], 'samples': {k: len(v) for k, v in data.items()}, 'turns': [], 'end': {}}
    missing = [k for k in TOPICS if len(data.get(k) or []) < 10]
    if missing:
        out.update(status='UNCERTAIN', reasons=['MISSING:' + ','.join(missing)])
        return out
    series = {k: unwrap(v) for k, v in data.items()}
    times = {k: [r[0] for r in v] for k, v in series.items()}
    truth, tt = series['truth'], times['truth']
    for a, b in turns(truth):
        dgt = at(truth, tt, b, 3) - at(truth, tt, a, 3)
        row = {'start_sim_s': round(a, 1), 'dur_s': round(b - a, 1), 'truth_turn_deg': round(math.degrees(dgt), 1)}
        for k in ('primary', 'f4_shadow'):
            s, ts = series[k], times[k]
            inside = [x for x in ts if a - MAX_GAP_S <= x <= b + 1.0 + MAX_GAP_S]
            if len(inside) < 2 or max(q - p for p, q in zip(inside, inside[1:])) > MAX_GAP_S or ts[0] > a or ts[-1] < b + 1.0:
                row[k] = None
                out['reasons'].append('GAP:%s@%.1f' % (k, a))
                continue
            d_est = at(s, ts, b + 1.0, 3) - at(s, ts, a, 3)
            ratio = d_est / (at(truth, tt, b + 1.0, 3) - at(truth, tt, a, 3))
            row[k] = {'ratio': round(ratio, 4), 'abs_error_deg': round(abs(math.degrees(
                d_est - (at(truth, tt, b + 1.0, 3) - at(truth, tt, a, 3)))), 2)}
        out['turns'].append(row)
    end = min(times[k][-1] for k in series)
    start = max(times[k][0] for k in series)
    for k in ('primary', 'f4_shadow'):
        s, ts = series[k], times[k]
        d_yaw = (at(s, ts, end, 3) - at(s, ts, start, 3)) - (at(truth, tt, end, 3) - at(truth, tt, start, 3))
        out['end'][k] = {'odom_yaw_error_deg': round(math.degrees(d_yaw), 2),
                         'odom_xy_error_m': round(math.hypot(at(s, ts, end, 1) - at(truth, tt, end, 1),
                                                            at(s, ts, end, 2) - at(truth, tt, end, 2)), 3)}
    usable = [r for r in out['turns'] if r.get('primary') and r.get('f4_shadow')]
    out['usable_turns'] = len(usable)
    if len(usable) < MIN_TURNS or len(usable) != len(out['turns']):
        out['status'] = 'UNCERTAIN'
        out['reasons'].append('TURNS usable %d / %d (min %d)' % (len(usable), len(out['turns']), MIN_TURNS))
    if usable:
        better = sum(abs(r['primary']['ratio'] - 1) < abs(r['f4_shadow']['ratio'] - 1) for r in usable)
        out['summary'] = {'turns_primary_closer': better, 'turns': len(usable),
                          'primary_all_closer': better == len(usable),
                          'mean_abs_error_deg': {k: round(sum(r[k]['abs_error_deg'] for r in usable) / len(usable), 2)
                                                 for k in ('primary', 'f4_shadow')}}
    return out


def read_bag(bag, wanted, types):
    from rclpy.serialization import deserialize_message
    rows = {t: [] for t in wanted}
    for f in sorted(glob.glob(str(Path(bag) / '*.db3'))):
        db = sqlite3.connect('file:%s?mode=ro&immutable=1' % quote(str(Path(f).resolve())), uri=True)
        for topic in wanted:
            for (blob,) in db.execute('SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name=? '
                                      'ORDER BY m.timestamp', (topic,)):
                rows[topic].append(deserialize_message(blob, types))
        db.close()
    return rows


def main(argv):
    from nav_msgs.msg import Odometry
    raw = read_bag(argv[1], list(TOPICS.values()), Odometry)
    data = {}
    for key, topic in TOPICS.items():
        data[key] = []
        for m in raw[topic]:
            q, p, s = m.pose.pose.orientation, m.pose.pose.position, m.header.stamp
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            data[key].append((s.sec + s.nanosec * 1e-9, p.x, p.y, yaw))
    out = compare(data)
    if '--central' in argv:
        from tf2_msgs.msg import TFMessage
        tf = read_bag(argv[argv.index('--central') + 1], ['/tf'], TFMessage)['/tf']
        steps, last = [], None
        for m in tf:
            for t in m.transforms:
                if t.header.frame_id.lstrip('/') == 'map' and t.child_frame_id.lstrip('/') == 'odom':
                    q, p = t.transform.rotation, t.transform.translation
                    cur = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
                    stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
                    if last is None or math.hypot(cur[0] - last[0], cur[1] - last[1]) > 0.005 or abs(wrap(cur[2] - last[2])) > 0.005:
                        steps.append({'sim_s': round(stamp, 2), 'x': round(cur[0], 3), 'y': round(cur[1], 3),
                                      'yaw_deg': round(math.degrees(cur[2]), 2)})
                        last = cur
        out['map_to_odom_changes'] = {'count': len(steps), 'steps': steps}
    print(json.dumps(out, ensure_ascii=False, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
