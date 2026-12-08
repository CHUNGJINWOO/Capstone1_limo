#!/usr/bin/env python3
"""12-03 실차 rosbag(읽기 전용)의 주행 명령에 회전 검사 후보를 오프라인 적용한다.

가정(후보에게 가장 유리한 조건): costmap·Depth는 신선하고 비어 있음, TF 정상. 즉 LiDAR 관측만으로 평가.
'observed_hit' 는 **분석 전용**: 관측된 반사점이 이동 영역에 있던 비율(미관측을 무시하는 방식은 노드에 없다).
사용: python3 -B replay_bags.py <결과.json> <bag.db3> [...]
"""
import bisect
import collections
import json
import sqlite3
import sys

import numpy as np
from geometry_msgs.msg import Twist
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

import rotation_guard_core as core

PER_CLASS = 400   # 가방·종류마다 균등 간격으로 뽑는 표본 수


def replay(path, p):
    db = sqlite3.connect(f'file:{path}?mode=ro&immutable=1', uri=True)
    ids = {n: i for i, n in db.execute('select id,name from topics')}
    if '/scan' not in ids or '/cmd_vel_smoothed' not in ids:
        return dict(bag=path, skipped='필요 토픽 없음')
    scans = db.execute('select timestamp,id from messages where topic_id=? order by timestamp', (ids['/scan'],)).fetchall()
    times = [t for t, _ in scans]
    by_class = collections.defaultdict(list)
    for t, data in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/cmd_vel_smoothed'],)):
        m = deserialize_message(data, Twist)
        by_class[core.command_class(m.linear.x, m.angular.z, p)].append((t, m.linear.x, m.angular.z))
    out = dict(bag=path, command_counts={k: len(v) for k, v in by_class.items()}, scans=len(scans), classes={})
    cache = {}
    for cls in ('rotate', 'curve'):
        rows = by_class.get(cls, [])
        if not rows:
            continue
        pick = [rows[int(i)] for i in np.linspace(0, len(rows) - 1, min(PER_CLASS, len(rows)))]
        reasons = collections.Counter()
        free_frac, hits, no_scan = [], 0, 0
        invalid_frac = []
        for t, v, w in pick:
            k = bisect.bisect_right(times, t) - 1
            if k < 0 or (t - times[k]) * 1e-9 > core.LIMITS['scan']:
                no_scan += 1
                reasons['block:scan:STALE'] += 1
                continue
            s = deserialize_message(db.execute('select data from messages where id=?', (scans[k][1],)).fetchone()[0], LaserScan)
            r = np.asarray(s.ranges, dtype=float)
            invalid_frac.append(float(np.mean(~(np.isfinite(r) & (r >= p.min_valid_range) & (r <= s.range_max)))))
            key = (round(max(v, 0.0), 2), round(w, 2))
            if key not in cache:
                cache[key] = core.required_points(*key, p)
            area = cache[key]
            counts = core.classify_with_scan(area, r, s.angle_min, s.angle_increment, s.range_max, p)
            free_frac.append(counts['free'] / len(area))
            hit = core.scan_hits(area, r, s.angle_min, s.angle_increment, s.range_max, p) > 0
            hits += hit
            inp = core.Inputs(scan=(r, s.angle_min, s.angle_increment, s.range_max), scan_age=(t - times[k]) * 1e-9,
                              depth_pts=np.empty((0, 2)), depth_age=0.0, costmap_pts=np.empty((0, 2)), costmap_age=0.0,
                              tf_age=0.0, laser_tf_ok=True)
            reasons[core.decide(v, w, inp, p)[2]] += 1
        n = len(pick) - no_scan
        out['classes'][cls] = dict(
            sampled=len(pick), reasons=dict(reasons), passed=sum(c for k, c in reasons.items() if k.startswith('pass')),
            observed_free_fraction_median=float(np.median(free_frac)) if free_frac else None,
            observed_free_fraction_max=float(np.max(free_frac)) if free_frac else None,
            observed_hit_samples=int(hits), observed_hit_ratio=hits / n if n else None,
            invalid_beam_fraction_median=float(np.median(invalid_frac)) if invalid_frac else None)
    return out


def main():
    p = core.Params()
    bags = []
    for b in sys.argv[2:]:
        try:
            bags.append(replay(b, p))
        except sqlite3.DatabaseError as error:      # 손상 가방은 지우지 않고 '읽지 못함'으로 기록
            bags.append(dict(bag=b, skipped=f'읽기 실패: {error}'))
    result = dict(params=p.__dict__, bags=bags)
    with open(sys.argv[1], 'x') as handle:          # 'x': 기존 결과는 덮어쓰지 않는다
        json.dump(result, handle, indent=1, ensure_ascii=False)
    for b in result['bags']:
        print(b['bag'].split('/')[-1], b.get('skipped') or '')
        for k, v in b.get('classes', {}).items():
            print(' ', k, json.dumps(v, ensure_ascii=False))


if __name__ == '__main__':
    main()
