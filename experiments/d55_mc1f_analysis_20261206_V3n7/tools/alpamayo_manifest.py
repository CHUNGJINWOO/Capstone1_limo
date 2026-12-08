#!/usr/bin/env python3
"""[d55] d54 기록을 Alpamayo 자료 후보로 '정리'만 한다(읽기 전용, 학습 없음, 원본 불변).

학습 메모
  * 구간: /odom 측정 속도로 이동/정지를 나눈다(|v|<0.02 & |w|<0.05 가 1 s 이상 = 정지). 명령(cmd_vel)은 기록되지 않았으므로 '행동 라벨'이 아니라 '측정 운동'이다.
  * RGB-D 쌍: /rec/rgb/compressed 와 /rec/depth/compressed 수신 시각 차 20 ms 이하를 쌍으로 센다(bag 수신 시각 기준).
  * 안전 상태: /safety/status 의 최빈값만 센다(필드 이름은 메시지 타입에 의존하므로 문자열로 요약).
사용: source /opt/ros/humble/setup.bash && /usr/bin/python3 -B alpamayo_manifest.py <bag> <새 manifest.json>
"""
import bisect, collections, glob, json, math, sqlite3, sys
from pathlib import Path

def main(bag, out):
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    if Path(out).exists(): sys.exit('출력이 이미 있음')
    rgb, dep, odom, safety = [], [], [], collections.Counter()
    from rosidl_runtime_py.utilities import get_message
    for db in sorted(glob.glob(bag + '/*.db3'), key=lambda p: int(p.rsplit('_', 1)[1].split('.')[0])):
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True)
        top = {i: (n, t) for i, n, t in c.execute('select id,name,type from topics')}
        ids = {n: i for i, (n, _) in top.items()}
        rgb += [t * 1e-9 for (t,) in c.execute('select timestamp from messages where topic_id=?', (ids['/rec/rgb/compressed'],))]
        dep += [t * 1e-9 for (t,) in c.execute('select timestamp from messages where topic_id=?', (ids['/rec/depth/compressed'],))]
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/odom'],)):
            m = deserialize_message(d, Odometry); odom.append((t * 1e-9, m.twist.twist.linear.x, m.twist.twist.angular.z))
        mt = get_message(top[ids['/safety/status']][1])
        for (d,) in c.execute('select data from messages where topic_id=?', (ids['/safety/status'],)):
            m = deserialize_message(d, mt)
            safety[' '.join(f'{k}={getattr(m, k)}' for k in ('state', 'reason', 'latched') if hasattr(m, k))] += 1
    rgb.sort(); dep.sort()
    pairs = 0
    for t in rgb:
        j = bisect.bisect_left(dep, t)
        if any(0 <= k < len(dep) and abs(dep[k] - t) <= 0.02 for k in (j - 1, j)): pairs += 1
    gaps = [b - a for a, b in zip(rgb, rgb[1:])]
    # 이동/정지 구간
    segs, cur, start = [], None, odom[0][0]
    for t, v, w in odom:
        mv = abs(v) >= 0.03 or abs(w) >= 0.08
        if cur is None: cur, start = mv, t
        elif mv != cur: segs.append((cur, start, t)); cur, start = mv, t
    segs.append((cur, start, odom[-1][0]))
    moving = [s for s in segs if s[0] and s[2] - s[1] >= 1.0]; still = [s for s in segs if not s[0] and s[2] - s[1] >= 1.0]
    longest_still = sorted(still, key=lambda s: s[1] - s[2])[:5]
    res = {'bag': bag, 'rgb_msgs': len(rgb), 'depth_msgs': len(dep), 'rgb_depth_pairs_within_20ms': pairs,
           'rgb_gap_max_s': round(max(gaps), 2), 'rgb_gaps_over_1s': sum(g > 1 for g in gaps),
           'moving_segments_ge_1s': len(moving), 'moving_time_s': round(sum(s[2] - s[1] for s in moving), 1),
           'still_segments_ge_1s': len(still), 'still_time_s': round(sum(s[2] - s[1] for s in still), 1),
           'longest_still_s_from_start': [(round(s[1] - odom[0][0], 1), round(s[2] - s[1], 1)) for s in longest_still],
           'safety_status_top': safety.most_common(6),
           'limits': ['cmd_vel/명령 기록 없음(자동 맵핑, cue 없음)', '행동 라벨 아님: 측정 odom 운동만', '지도·정지 원인 라벨 없음', 'RGB 5 Hz 압축/Depth 16UC1 PNG']}
    with open(out, 'x') as f: json.dump(res, f, indent=1, ensure_ascii=False)
    print(json.dumps(res, ensure_ascii=False, indent=1))

if __name__ == '__main__': main(sys.argv[1], sys.argv[2])
