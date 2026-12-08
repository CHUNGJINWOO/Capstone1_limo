#!/usr/bin/env python3
"""Call Nav2 ComputePathToPose for every case and log success, path length, wall-clock time, planner-reported time and path clearance. Needs a running planner_server
(see run_planner_bench.sh). usage: planner_bench.py CASES.json OUT.json --map MAP.yaml [--planner GridBased] [--timeout 10]"""
import argparse, json, math, os, time, warnings
warnings.filterwarnings('ignore')
import numpy as np, rclpy, yaml
from PIL import Image
from scipy import ndimage as ndi
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.node import Node

ap = argparse.ArgumentParser(); ap.add_argument('cases'); ap.add_argument('out'); ap.add_argument('--map', required=True); ap.add_argument('--planner', default='GridBased'); ap.add_argument('--timeout', type=float, default=10.0)
a = ap.parse_args()
mm = yaml.safe_load(open(a.map)); img = np.array(Image.open(os.path.join(os.path.dirname(a.map), mm['image'])))
res = mm['resolution']; ox, oy = mm['origin'][:2]; H, W = img.shape
occ = (255 - img) / 255.0 > mm['occupied_thresh']; dist = ndi.distance_transform_edt(~occ) * res
rclpy.init(); n = Node('planner_bench'); cl = ActionClient(n, ComputePathToPose, 'compute_path_to_pose')
assert cl.wait_for_server(timeout_sec=30), 'planner_server action not available'


def pose(x, y):
    p = PoseStamped(); p.header.frame_id = 'map'; p.pose.position.x = float(x); p.pose.position.y = float(y); p.pose.orientation.w = 1.0; return p


def clearance(path):
    out = []
    for q in path:
        cx = int((q.pose.position.x - ox) / res); cy = H - 1 - int((q.pose.position.y - oy) / res)
        out.append(dist[cy, cx] if 0 <= cx < W and 0 <= cy < H else 0.0)
    return min(out) if out else None


rows = []
for c in json.load(open(a.cases))['cases']:
    g = ComputePathToPose.Goal(); g.goal = pose(*c['goal']); g.start = pose(*c['start']); g.use_start = True; g.planner_id = a.planner
    t0 = time.perf_counter(); fut = cl.send_goal_async(g); rclpy.spin_until_future_complete(n, fut, timeout_sec=a.timeout)
    gh = fut.result(); r = {'id': c['id'], 'kind': c['kind'], 'euclid_m': c.get('euclid_m')}
    if gh is None or not gh.accepted:
        r.update(status='REJECTED'); rows.append(r); continue
    rf = gh.get_result_async(); rclpy.spin_until_future_complete(n, rf, timeout_sec=a.timeout); res_ = rf.result()
    wall = (time.perf_counter() - t0) * 1000
    if res_ is None:
        r.update(status='TIMEOUT', wall_ms=round(wall, 1)); rows.append(r); continue
    path = res_.result.path.poses
    plen = sum(math.hypot(path[i + 1].pose.position.x - path[i].pose.position.x, path[i + 1].pose.position.y - path[i].pose.position.y) for i in range(len(path) - 1))
    pt = res_.result.planning_time; r.update(status=int(res_.status), poses=len(path), path_m=round(plen, 3), wall_ms=round(wall, 1),
                                                   planner_ms=round(pt.sec * 1e3 + pt.nanosec / 1e6, 2), min_clearance_m=None if not path else round(float(clearance(path)), 3))
    rows.append(r)
json.dump({'planner': a.planner, 'rows': rows}, open(a.out, 'w'), indent=1)
print('done', len(rows), 'cases;', sum(1 for r in rows if r.get('poses')), 'with a path')
rclpy.shutdown()
