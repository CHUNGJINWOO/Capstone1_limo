#!/usr/bin/env python3
"""Position error of remembered cells against spawned obstacles of KNOWN geometry (Office follow-up runs of tools/run_office2.py).
For every /collision_monitor/memory_points message (fixed2: points in base_footprint) the points are put into the world with the GROUND-TRUTH robot
pose of the same stamp and compared with the obstacle surfaces. Reported separately while the obstacle is inside the Depth view and while it is not
(held cells). The odometry error over the same run is computed by tools/odom_error_analysis.py; this tool measures the TOTAL error the monitor sees.
usage: cell_error_vs_gt.py <run_dir (contains bag/, meta.json)> <out.json>"""
import json, math, os, sys
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
def yaw_of(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
run, out = sys.argv[1], sys.argv[2]; meta = json.load(open(os.path.join(run, 'meta.json'))); sp = meta['spawn_world_xyyaw']; objs = meta['scenario_def'].get('objects', [])
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=os.path.join(run, 'bag'), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', '')); gt = []; mem = []
while r.has_next():
    topic, data, t = r.read_next()
    if topic == '/ground_truth/world_odom':
        m = deserialize_message(data, Odometry); gt.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)))
    elif topic == '/collision_monitor/memory_points':
        m = deserialize_message(data, PointCloud2)
        if m.header.frame_id == 'base_footprint': mem.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, np.array([(p[0], p[1]) for p in point_cloud2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)]).reshape(-1, 2)))
gt = np.array(gt); rows = []
def surf(o, px, py):
    ox, oy = sp[0] + o['x'], sp[1] + o['y']
    if o['type'] == 'cyl': return np.hypot(px - ox, py - oy) - o['r']
    dx, dy = np.abs(px - ox) - o['sx'] / 2, np.abs(py - oy) - o['sy'] / 2; return np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) + np.minimum(np.maximum(dx, dy), 0)
for st, pts in mem[::4]:
    if not len(pts) or abs(pts[0, 0]) > 50: continue
    g = gt[min(np.searchsorted(gt[:, 0], st), len(gt) - 1)]; c, s = math.cos(g[3]), math.sin(g[3]); wx = g[1] + pts[:, 0] * c - pts[:, 1] * s; wy = g[2] + pts[:, 0] * s + pts[:, 1] * c
    for o in objs:
        ox, oy = sp[0] + o['x'], sp[1] + o['y']; d = surf(o, wx, wy); near = d < 0.30
        if not near.any(): continue
        cam = (g[1] + 0.12 * c, g[2] + 0.12 * s); dc = math.hypot(ox - cam[0], oy - cam[1]); bear = abs((math.atan2(oy - cam[1], ox - cam[0]) - g[3] + math.pi) % (2 * math.pi) - math.pi)
        in_view = dc >= 0.55 and bear <= math.radians(30)
        rows.append(dict(t=st - gt[0, 0], obj=o['name'], in_depth_view=bool(in_view), n=int(near.sum()), err_mean=float(np.mean(np.abs(d[near]))), err_max=float(np.max(np.abs(d[near]))), toward_robot=float(np.min(np.hypot(wx[near] - g[1], wy[near] - g[2])) - max(0.0, float(surf(o, np.array([g[1]]), np.array([g[2]]))[0]))),
                         robot_to_obj_m=float(math.hypot(ox - g[1], oy - g[2]))))
def stat(sel, k):
    v = np.array([x[k] for x in sel]); return None if not len(v) else dict(n=int(len(v)), median=round(float(np.median(v)), 3), p90=round(float(np.percentile(v, 90)), 3), max=round(float(v.max()), 3), min=round(float(v.min()), 3))
res = dict(run=run, objects=[o['name'] for o in objs], samples=len(rows),
           in_view=dict(cell_to_surface_abs_m=stat([x for x in rows if x['in_depth_view']], 'err_mean'), worst=stat([x for x in rows if x['in_depth_view']], 'err_max')),
           held_out_of_view=dict(cell_to_surface_abs_m=stat([x for x in rows if not x['in_depth_view']], 'err_mean'), worst=stat([x for x in rows if not x['in_depth_view']], 'err_max'),
                                 nearest_cell_minus_true_surface_distance_m=stat([x for x in rows if not x['in_depth_view']], 'toward_robot')),
           note='nearest_cell_minus_true_surface_distance < 0 means the memory believes the obstacle is CLOSER to the robot centre than it really is')
json.dump(dict(summary=res, rows=rows[::3]), open(out, 'w')); print(json.dumps(res, indent=1))
