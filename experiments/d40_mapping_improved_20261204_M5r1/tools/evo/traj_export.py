#!/usr/bin/env python3
"""rosbag2 에서 세 궤적을 TUM 형식으로 뽑는다(읽기만). 사용: traj_export.py <bag 폴더> <새 출력 폴더>

  wheel.tum  /odom               바퀴 odom (driver 시작점 기준)
  ekf.tum    /odometry/filtered  EKF 결과 (odom 좌표계)
  slam.tum   map→odom(/tf) ∘ EKF  SLAM Toolbox 가 보정한 자세 (map 좌표계)
  corr.csv   시각, map→odom 의 x y yaw (SLAM 이 odom 을 얼마나 고쳤는지)

학습 메모
  * **어느 것도 참값이 아니다.** 세 궤적의 차이는 '서로 얼마나 다른가'일 뿐 어느 것이 맞는지 말해 주지 않는다.
  * slam 은 EKF 위에 SLAM 의 보정(map→odom)을 얹은 값이라 EKF 와 독립이 아니다.
  * map→odom 이 아직 없던 앞부분은 slam.tum 에 넣지 않는다(0 으로 채우지 않는다).
"""
import json
import math
import sys
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def sec(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def main():
    bag, out = sys.argv[1], Path(sys.argv[2])
    out.mkdir(parents=True)
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    want = {'/odom': 'wheel', '/odometry/filtered': 'ekf', '/tf': 'tf'}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(want)))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in want}
    files = {k: open(out / (k + '.tum'), 'w') for k in ('wheel', 'ekf', 'slam')}
    corr_f = open(out / 'corr.csv', 'w')
    corr_f.write('t,x,y,yaw\n')
    last, corr, n = {}, None, {'wheel': 0, 'ekf': 0, 'slam': 0, 'corr': 0}

    def put(name, t, x, y, a):
        if t <= last.get(name, -1):
            return
        last[name] = t
        files[name].write('%.6f %.5f %.5f 0 0 0 %.6f %.6f\n' % (t, x, y, math.sin(a / 2), math.cos(a / 2)))
        n[name] += 1

    while r.has_next():
        topic, data, stamp = r.read_next()
        m = deserialize_message(data, types[topic])
        if topic == '/tf':
            for tr in m.transforms:
                if tr.header.frame_id.lstrip('/') == 'map' and tr.child_frame_id.lstrip('/') == 'odom':
                    p = tr.transform.translation
                    corr = (p.x, p.y, yaw(tr.transform.rotation))
                    corr_f.write('%.3f,%.4f,%.4f,%.5f\n' % (stamp * 1e-9, *corr))
                    n['corr'] += 1
            continue
        p = m.pose.pose
        x, y, a, t = p.position.x, p.position.y, yaw(p.orientation), sec(m.header)
        put(want[topic], t, x, y, a)
        if topic == '/odometry/filtered' and corr:
            cx, cy, ca = corr
            put('slam', t, cx + math.cos(ca) * x - math.sin(ca) * y, cy + math.sin(ca) * x + math.cos(ca) * y, ca + a)
    for f in list(files.values()) + [corr_f]:
        f.close()
    (out / 'counts.json').write_text(json.dumps(dict(n, bag=bag)))
    print(json.dumps(n))
    if min(n.values()) < 10:
        raise SystemExit('FAIL 궤적이 비었거나 너무 짧음')


main()
