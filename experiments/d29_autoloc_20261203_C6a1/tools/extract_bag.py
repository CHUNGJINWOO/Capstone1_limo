#!/usr/bin/env python3
"""[Claude-06 12-03] 맵핑 rosbag(읽기 전용)에서 평가 표본 추출: 최종 /map, 표본 시각의 /scan, 참조 자세(SLAM map→odom ∘ EKF odom→base_footprint ∘ 정적 TF).
참조 자세는 같은 실행의 SLAM 추정이며 실측 참값이 아니다. 사용: python3 -s extract_bag.py <bag 폴더> <out.npz> [표본 간격 s] [사용 상한 s] [사용 하한 s] (SLAM 초기화 사이 한 세션만 고른다)"""
import bisect, math, sys
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def se2(t):
    q = t.rotation
    return (t.translation.x, t.translation.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))


def mul(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0]+c*b[0]-s*b[1], a[1]+s*b[0]+c*b[1], math.atan2(math.sin(a[2]+b[2]), math.cos(a[2]+b[2])))


def main():
    bag, out, step = sys.argv[1], Path(sys.argv[2]), float(sys.argv[3]) if len(sys.argv) > 3 else 10.0
    tmax = float(sys.argv[4]) if len(sys.argv) > 4 else 1e18; tmin = float(sys.argv[5]) if len(sys.argv) > 5 else 0.0; t_first = None
    if out.exists(): sys.exit(f'이미 있음: {out}')
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', '/scan', '/map']))
    cls = {k: get_message(types[k]) for k in ('/tf', '/tf_static', '/scan', '/map') if k in types}
    mo, ob, static, scans, grid, ekf = [], [], {}, [], None, []
    last = None
    while r.has_next():
        tp, d, t = r.read_next(); t_first = t_first or t
        if ((t-t_first)*1e-9 > tmax or (t-t_first)*1e-9 < tmin) and tp != '/tf_static': continue
        m = deserialize_message(d, cls[tp])
        if tp in ('/tf', '/tf_static'):
            for tr in m.transforms:
                k = (tr.header.frame_id, tr.child_frame_id); st = tr.header.stamp.sec+tr.header.stamp.nanosec*1e-9
                if tp == '/tf_static': static[k] = se2(tr.transform)
                elif k == ('map', 'odom'): mo.append((t*1e-9, se2(tr.transform)))
                elif k == ('odom', 'base_footprint'): ob.append((st, se2(tr.transform)))
        elif tp == '/scan':
            st = m.header.stamp.sec+m.header.stamp.nanosec*1e-9
            if last is None or st-last >= step:
                last = st; scans.append((st, t*1e-9, np.array(m.ranges, np.float32), m.angle_min, m.angle_increment, m.range_min, m.range_max))
        elif tp == '/map':
            grid = m
    ob.sort(); mo.sort()
    tob = [a for a, _ in ob]; tmo = [a for a, _ in mo]
    base_laser = mul(static[('base_footprint', 'base_link')], static[('base_link', 'laser_link')])
    S, R, meta, ref = [], [], [], []
    for st, rt, rng, a0, inc, rmin, rmax in scans:
        i = bisect.bisect_left(tob, st); j = bisect.bisect_right(tmo, rt)-1
        if i <= 0 or i >= len(ob) or j < 0 or tob[i]-tob[i-1] > .2: continue
        (t0, p0), (t1, p1) = ob[i-1], ob[i]; w = (st-t0)/max(t1-t0, 1e-6)
        p = (p0[0]+w*(p1[0]-p0[0]), p0[1]+w*(p1[1]-p0[1]), p0[2]+w*math.atan2(math.sin(p1[2]-p0[2]), math.cos(p1[2]-p0[2])))
        k = bisect.bisect_left(tob, st-1.0); q = ob[k][1] if k < len(ob) else p
        speed = math.hypot(p[0]-q[0], p[1]-q[1]); turn = abs(math.atan2(math.sin(p[2]-q[2]), math.cos(p[2]-q[2])))
        base = mul(mo[j][1], p)
        ref.append((*mul(base, base_laser), *base, speed, turn)); S.append(st)
        pad = np.full(260, np.nan, np.float32); pad[:len(rng)] = rng; R.append(pad); meta.append((len(rng), a0, inc, rmin, rmax))
    info = grid.info
    q = info.origin.orientation
    data = np.array(grid.data, np.int8).reshape(info.height, info.width)
    np.savez_compressed(out, grid=data, res=info.resolution, origin=(info.origin.position.x, info.origin.position.y, math.atan2(2*(q.w*q.z), 1-2*q.z*q.z)),
                        stamps=np.array(S), ranges=np.array(R), meta=np.array(meta), ref=np.array(ref), base_laser=np.array(base_laser))
    print(out.name, 'samples', len(S), 'map', data.shape, 'occ', int((data >= 65).sum()), 'free', int((data == 0).sum() + ((data > 0) & (data < 25)).sum()))


main()
