#!/usr/bin/env python3
"""F4 odometry (/odom_nav2) vs Gazebo ground truth (/ground_truth/world_odom): relative pose error (RPE) over horizons, split by how much the robot
rotated / translated in the window. The RPE over a horizon h is exactly how far a remembered cell that was last observed h seconds ago has shifted
relative to the robot (the absolute odometry error does not matter for the memory, only the error accumulated since the last observation).
usage: odom_error_analysis.py <out.json> <bag_dir> [<bag_dir> ...]"""
import json, math, sys
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi
def load(bag):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', '')); g, o = [], []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic not in ('/ground_truth/world_odom', '/odom_nav2'): continue
        m = deserialize_message(data, Odometry); (g if topic.startswith('/ground') else o).append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)))
    return np.array(g), np.array(o)
def rel(a, b):                                        # pose b expressed in the frame of pose a
    dx, dy = b[1] - a[1], b[2] - a[2]; c, s = math.cos(a[3]), math.sin(a[3]); return dx * c + dy * s, -dx * s + dy * c, wrap(b[3] - a[3])
rows = []; per_bag = {}
for bag in sys.argv[2:]:
    g, o = load(bag)
    if len(g) < 100 or len(o) < 100: continue
    gi = lambda t: g[min(np.searchsorted(g[:, 0], t), len(g) - 1)]
    cum_d = np.concatenate([[0], np.cumsum(np.hypot(np.diff(g[:, 1]), np.diff(g[:, 2])))]); cum_r = np.concatenate([[0], np.cumsum(np.abs(wrap(np.diff(g[:, 3]))))])
    gidx = lambda t: min(np.searchsorted(g[:, 0], t), len(g) - 1)
    n = 0
    for h in (1.0, 2.0, 5.0, 10.0):
        for i in range(0, len(o), 5):                 # every 0.5 s
            t0 = o[i, 0]; j = np.searchsorted(o[:, 0], t0 + h)
            if j >= len(o): break
            ro = rel(o[i], o[j]); a, b = gidx(t0), gidx(o[j, 0]); rg = rel(g[a], g[b])
            rows.append(dict(bag=bag.split('runs/')[-1], h=h, dist=float(cum_d[b] - cum_d[a]), rot=float(cum_r[b] - cum_r[a]), e_xy=math.hypot(ro[0] - rg[0], ro[1] - rg[1]), e_yaw=abs(wrap(ro[2] - rg[2])))); n += 1
    # absolute error at the end (both relative to their first common sample)
    t0 = max(g[0, 0], o[0, 0]); ro = rel(o[np.searchsorted(o[:, 0], t0)], o[-1]); rg = rel(g[gidx(t0)], g[gidx(o[-1, 0])])
    per_bag[bag.split('runs/')[-1]] = dict(duration_s=round(float(o[-1, 0] - t0), 1), gt_distance_m=round(float(cum_d[-1]), 2), gt_rotation_rad=round(float(cum_r[-1]), 1),
                                           final_abs_error_m=round(math.hypot(ro[0] - rg[0], ro[1] - rg[1]), 3), final_yaw_error_deg=round(math.degrees(abs(wrap(ro[2] - rg[2]))), 1), windows=n)
def stat(sel, key):
    v = np.array([r[key] for r in sel]); return None if not len(v) else dict(n=int(len(v)), median=round(float(np.median(v)), 3), p90=round(float(np.percentile(v, 90)), 3), max=round(float(v.max()), 3))
classes = {'stationary (dist<0.02 m, rot<0.05 rad)': lambda r: r['dist'] < 0.02 and r['rot'] < 0.05, 'translation only (rot<0.2 rad)': lambda r: r['dist'] >= 0.1 and r['rot'] < 0.2,
           'rotation in place (dist<0.05 m, rot>=0.3 rad)': lambda r: r['dist'] < 0.05 and r['rot'] >= 0.3, 'turning while driving (rot 0.2..1.0 rad)': lambda r: r['dist'] >= 0.1 and 0.2 <= r['rot'] < 1.0,
           'strong turning while driving (rot>=1.0 rad)': lambda r: r['dist'] >= 0.1 and r['rot'] >= 1.0}
table = {}
for h in (1.0, 2.0, 5.0, 10.0):
    for name, f in classes.items():
        sel = [r for r in rows if r['h'] == h and f(r)]
        if sel: table[f'h={h:g}s | {name}'] = dict(e_xy_m=stat(sel, 'e_xy'), e_yaw_deg={k: (round(math.degrees(v), 1) if k != 'n' else v) for k, v in stat(sel, 'e_yaw').items()})
A = np.array([[r['dist'], r['rot']] for r in rows if r['h'] == 5.0]); y = np.array([r['e_xy'] for r in rows if r['h'] == 5.0]); coef = np.linalg.lstsq(A, y, rcond=None)[0] if len(A) else [None, None]
out = dict(per_bag=per_bag, rpe=table, model_h5=dict(e_xy_per_m=round(float(coef[0]), 4), e_xy_per_rad=round(float(coef[1]), 4), note='least squares e_xy ~ a*distance + b*rotation over 5 s windows'),
           exceed={f'h={h:g}s': {f'e_xy>{thr}': round(float(np.mean([r['e_xy'] > thr for r in rows if r['h'] == h])), 3) for thr in (0.03, 0.05, 0.10)} for h in (1.0, 2.0, 5.0, 10.0)})
json.dump(out, open(sys.argv[1], 'w'), indent=1); print(json.dumps(out, indent=1))
