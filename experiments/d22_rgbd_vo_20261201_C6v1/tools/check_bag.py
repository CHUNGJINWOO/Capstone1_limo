#!/usr/bin/env python3
"""자율 주행 기록(rosbag2 sqlite3)의 누락·간격·시각 검사(읽기 전용, 노트북). 사용(ROS source 뒤):
  python3 -s -B tools/check_bag.py <bag 폴더> [--set drivevo] [--out 새파일.json]
끝 줄 RECORD_OK(0) / RECORD_INCOMPLETE(4). **기록이 채워졌는지만 본다. 주행·정지 기능의 검증이 아니다.**"""
import argparse
import glob
import json
import sqlite3
import sys

import numpy as np

# 필수: 한 건도 없으면 INCOMPLETE. 선택: 구성에 따라 없을 수 있어 개수만 보고.
SETS = {
    'drivevo': {
        'required': ['/scan', '/tf', '/tf_static', '/odom', '/imu', '/limo_status', '/odometry/lidar_odom', '/odom_nav2', '/cmd_vel',
                     '/stall_detector/status_json', '/camera/depth/ldc', '/camera/depth/camera_info', '/camera/color/image_raw/compressed',
                     '/camera/color/camera_info'],
        'optional': ['/odometry/filtered', '/cmd_vel_raw', '/cmd_vel_locked', '/fleet/nav_cmd_vel', '/fleet/motion_watchdog/status',
                     '/stall_detector/virtual_bumper_cloud', '/depth_obstacles/points', '/auto_mapping/depth_status', '/edge/status_json',
                     '/edge/heartbeat', '/edge/clock_health', '/rosout'],
    },
}
# header.stamp 로 간격을 보는 센서 토픽과 '긴 공백'으로 볼 값(s). 후보 값이며 안전 판정 기준이 아니다.
STAMPED = {'/scan': 0.5, '/imu': 0.2, '/odom': 0.2, '/odometry/lidar_odom': 0.5, '/odom_nav2': 0.5, '/odometry/filtered': 0.2,
           '/camera/depth/ldc': 0.5, '/camera/depth/camera_info': 0.5, '/camera/color/image_raw/compressed': 0.5, '/camera/color/camera_info': 0.5}


def header_stamp(data):
    """CDR(little endian) 메시지 머리의 std_msgs/Header.stamp. 첫 필드가 header 인 형식에만 쓴다."""
    sec = int.from_bytes(data[4:8], 'little', signed=True)
    nsec = int.from_bytes(data[8:12], 'little')
    return sec + nsec * 1e-9


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('bag')
    ap.add_argument('--set', default='drivevo', choices=sorted(SETS))
    ap.add_argument('--out')
    a = ap.parse_args()
    dbs = sorted(glob.glob(a.bag.rstrip('/') + '/*.db3'))
    if not dbs:
        print('RECORD_INCOMPLETE *.db3 없음')
        sys.exit(4)
    info = {}
    t0, t1 = None, None
    for db in dbs:
        c = sqlite3.connect('file:%s?mode=ro&immutable=1' % db, uri=True)
        for tid, name in c.execute('select id,name from topics').fetchall():
            e = info.setdefault(name, {'rx': [], 'hs': [], 'bytes': 0})
            if name in STAMPED:
                for ts, head, n in c.execute('select timestamp, substr(data,1,12), length(data) from messages where topic_id=? order by timestamp', (tid,)):
                    e['rx'].append(ts * 1e-9); e['hs'].append(header_stamp(head)); e['bytes'] += n
            else:
                for ts, n in c.execute('select timestamp, length(data) from messages where topic_id=? order by timestamp', (tid,)):
                    e['rx'].append(ts * 1e-9); e['bytes'] += n
        lo, hi = c.execute('select min(timestamp), max(timestamp) from messages').fetchone()
        if lo is not None:
            t0 = lo * 1e-9 if t0 is None else min(t0, lo * 1e-9)
            t1 = hi * 1e-9 if t1 is None else max(t1, hi * 1e-9)
        c.close()
    dur = (t1 - t0) if t0 is not None else 0.0
    spec = SETS[a.set]
    rep = {'bag': a.bag, 'set': a.set, 'start_epoch': t0, 'end_epoch': t1, 'duration_s': round(dur, 2), 'topics': {}}
    problems = []
    for name in sorted(set(spec['required'] + spec['optional']) | set(info)):
        e = info.get(name)
        n = 0 if not e else len(e['rx'])
        r = {'count': n, 'required': name in spec['required']}
        if n:
            r['hz'] = round(n / dur, 2) if dur > 0 else None
            r['MB_per_s'] = round(e['bytes'] / 1e6 / max(dur, 1e-9), 3)
            if name in STAMPED:
                hs = np.array(e['hs']); rx = np.array(e['rx'])
                d = np.diff(hs)
                r['stamp_max_gap_s'] = round(float(d.max()), 3) if len(d) else None
                r['stamp_not_increasing'] = int((d <= 0).sum())
                r['record_minus_stamp_s_p50_p95'] = [round(float(v), 4) for v in np.percentile(rx - hs, [50, 95])]
                r['first_after_start_s'] = round(float(rx[0] - t0), 2)
                r['last_before_end_s'] = round(float(t1 - rx[-1]), 2)
                if name in spec['required']:
                    if len(d) and d.max() > STAMPED[name]:
                        problems.append('GAP %s %.2f s' % (name, d.max()))
                    if (d <= 0).any():
                        problems.append('STAMP_ORDER %s %d' % (name, int((d <= 0).sum())))
                    if rx[0] - t0 > 2.0 or t1 - rx[-1] > 2.0:
                        problems.append('PARTIAL %s (시작 뒤 %.1f s, 끝 전 %.1f s)' % (name, rx[0] - t0, t1 - rx[-1]))
        rep['topics'][name] = r
    missing = [n for n in spec['required'] if not rep['topics'][n]['count']]
    rep['missing_required'] = missing
    rep['warnings'] = problems                                    # 공백·순서는 경고(사람이 구간별로 판단)
    rep['total_MB_per_s'] = round(sum(e['bytes'] for e in info.values()) / 1e6 / max(dur, 1e-9), 3)
    rep['result'] = 'RECORD_INCOMPLETE' if missing or dur <= 0 else 'RECORD_OK'
    if a.out:
        with open(a.out, 'x') as f:
            json.dump(rep, f, indent=1, ensure_ascii=False)
    print('duration %.1f s, %.2f MB/s' % (dur, rep['total_MB_per_s']))
    for n, r in rep['topics'].items():
        print('  %s %-40s n=%d %s' % ('*' if r['required'] else ' ', n, r['count'],
                                      '' if not r['count'] else 'hz=%s MB/s=%s gap=%s' % (r.get('hz'), r.get('MB_per_s'), r.get('stamp_max_gap_s', '-'))))
    for w in problems:
        print('WARN', w)
    print(rep['result'] + ('' if not missing else ' 없는 필수 토픽: ' + ' '.join(missing)))
    sys.exit(0 if rep['result'] == 'RECORD_OK' else 4)


if __name__ == '__main__':
    main()
