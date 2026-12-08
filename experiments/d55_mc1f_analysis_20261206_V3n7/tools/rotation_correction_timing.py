#!/usr/bin/env python3
"""[d55 후속] 회전 종료·다음 이동 시작을 기준으로 map→odom yaw 보정이 언제 들어가는지 0.5 s 칸으로 센다(읽기 전용).
사용: python3 -B rotation_correction_timing.py <bag> <새 json>   (ROS 환경 source 필요)
"""
import glob, json, math, sqlite3, sys
from pathlib import Path
import numpy as np

def yaw_of(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

def main(bag, out):
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from tf2_msgs.msg import TFMessage
    assert not Path(out).exists()
    G, V, MO = [], [], []
    for db in sorted(glob.glob(bag+'/*.db3'), key=lambda p: int(p.rsplit('_', 1)[1].split('.')[0])):
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True); ids = {n: i for i, n in c.execute('select id,name from topics')}
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/imu'],)): G.append((t*1e-9, deserialize_message(d, Imu).angular_velocity.z))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/odom'],)): V.append((t*1e-9, deserialize_message(d, Odometry).twist.twist.linear.x))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/tf'],)):
            for tr in deserialize_message(d, TFMessage).transforms:
                if (tr.header.frame_id, tr.child_frame_id) == ('map', 'odom'): MO.append((t*1e-9, yaw_of(tr.transform.rotation), tr.transform.translation.x, tr.transform.translation.y))
    tg = np.array([x[0] for x in G]); gz = np.array([x[1] for x in G]); tv = np.array([x[0] for x in V]); vx = np.array([x[1] for x in V])
    tm = np.array([x[0] for x in MO]); ym = np.unwrap([x[1] for x in MO]); xm = np.array([x[2] for x in MO]); yy = np.array([x[3] for x in MO])
    sm = np.convolve(np.abs(gz), np.ones(50)/50, 'same'); on = sm > 0.3; eps = []; i = 0
    while i < len(on):
        if on[i]:
            j = i
            while j+1 < len(on) and on[j+1]: j += 1
            if tg[j]-tg[i] >= 1.0: eps.append((tg[i], tg[j]))
            i = j+1
        else: i += 1
    dy = np.abs(np.diff(ym)); dxy = np.hypot(np.diff(xm), np.diff(yy)); tmid = tm[1:]
    edges = np.arange(-2.0, 10.01, 0.5); end_y = np.zeros(len(edges)-1); end_xy = np.zeros(len(edges)-1); nxt_y = np.zeros(len(edges)-1); nxt_xy = np.zeros(len(edges)-1); lag = []
    for a, b in eps:
        k = np.flatnonzero((tv > b) & (np.abs(vx) > 0.03))
        s = tv[k[0]] if len(k) else None
        for e0, (lo, hi) in enumerate(zip(edges[:-1], edges[1:])):
            m = (tmid >= b+lo) & (tmid < b+hi); end_y[e0] += dy[m].sum(); end_xy[e0] += dxy[m].sum()
            if s is not None:
                m2 = (tmid >= s+lo) & (tmid < s+hi); nxt_y[e0] += dy[m2].sum(); nxt_xy[e0] += dxy[m2].sum()
        if s is not None: lag.append(s-b)
    f = lambda v: [round(math.degrees(x), 2) for x in v]
    res = {'n_episodes': len(eps), 'bins_s': edges.tolist(), 'abs_yaw_deg_by_bin_after_rotation_end': f(end_y), 'abs_xy_m_by_bin_after_rotation_end': [round(x, 3) for x in end_xy],
           'abs_yaw_deg_by_bin_after_next_translation_start': f(nxt_y), 'abs_xy_m_by_bin_after_next_translation_start': [round(x, 3) for x in nxt_xy],
           'rotation_end_to_next_translation_s_median': float(np.median(lag)) if lag else None, 'n_next_translation_found': len(lag)}
    Path(out).write_text(json.dumps(res, indent=1)); print(json.dumps(res, indent=1))

if __name__ == '__main__': main(sys.argv[1], sys.argv[2])
