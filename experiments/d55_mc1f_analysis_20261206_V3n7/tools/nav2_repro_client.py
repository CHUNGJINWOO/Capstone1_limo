#!/usr/bin/env python3
"""[d55 후속] 격리 Nav2 planner 에 같은 시작·목표로 ComputePathToPose 를 보내고 시작 셀 주변 비용을 읽는다(노트북 전용).
시작/목표는 실차 로그(launch.log)에서 옮긴 값. 양성 대조: 같은 지도에서 정상 주행했던 (1.74,0.56)→(1.97,2.79).
사용: python3 -B nav2_repro_client.py <새 json>
"""
import json, math, sys, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap

CASES = [('stall_start->(-0.33,8.39)', (1.03, 5.93), (-0.33, 8.39)), ('stall_start->(0.17,6.39)', (1.03, 5.93), (0.17, 6.39)), ('stall_start->(0.47,6.19)', (1.02, 5.94), (0.47, 6.19)),
         ('stall_start->(1.71,-4.72)', (1.02, 5.94), (1.71, -4.72)), ('control(1.74,0.56)->(1.97,2.79)', (1.74, 0.56), (1.97, 2.79)), ('control(2.13,4.13)->(1.62,5.69)', (2.13, 4.13), (1.62, 5.69)),
         ('prestall(1.35,6.04)->(-0.33,8.39)', (1.35, 6.04), (-0.33, 8.39))]
def ps(x, y, node):
    p = PoseStamped(); p.header.frame_id = 'map'; p.header.stamp = node.get_clock().now().to_msg(); p.pose.position.x = x; p.pose.position.y = y; p.pose.orientation.w = 1.0; return p
rclpy.init(); n = Node('repro'); ac = ActionClient(n, ComputePathToPose, 'compute_path_to_pose'); assert ac.wait_for_server(timeout_sec=60)
out = {'cases': []}
for name, s, g in CASES:
    goal = ComputePathToPose.Goal(); goal.start = ps(*s, n); goal.goal = ps(*g, n); goal.use_start = True; goal.planner_id = 'GridBased'
    f = ac.send_goal_async(goal); rclpy.spin_until_future_complete(n, f, timeout_sec=20); gh = f.result()
    if gh is None or not gh.accepted: out['cases'].append({'case': name, 'result': 'rejected'}); continue
    r = gh.get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=20)
    res = r.result(); ok = res is not None and res.status == 4 and len(res.result.path.poses) > 0
    out['cases'].append({'case': name, 'status': None if res is None else int(res.status), 'path_poses': 0 if res is None else len(res.result.path.poses), 'ok': bool(ok)})
cl = n.create_client(GetCostmap, '/global_costmap/get_costmap'); 
if cl.wait_for_service(timeout_sec=20):
    rq = GetCostmap.Request(); f = cl.call_async(rq); rclpy.spin_until_future_complete(n, f, timeout_sec=20); cm = f.result().map
    W, H, res_, ox, oy = cm.metadata.size_x, cm.metadata.size_y, cm.metadata.resolution, cm.metadata.origin.position.x, cm.metadata.origin.position.y
    def cost(x, y):
        i = int((x-ox)/res_); j = int((y-oy)/res_); return int(cm.data[j*W+i]) if 0 <= i < W and 0 <= j < H else None
    def ring(x, y):
        return {f'{r:.2f}m': [cost(x+r*math.cos(a), y+r*math.sin(a)) for a in [k*math.pi/4 for k in range(8)]] for r in (0.0, 0.1, 0.2, 0.3)}
    out['costmap_size'] = [W, H, res_]; out['cost_at_stall_start'] = cost(1.02, 5.94); out['cost_ring_at_stall_start(8 directions)'] = ring(1.02, 5.94); out['cost_at_control_start'] = cost(1.74, 0.56)
    # 주변 0.5 m 안의 비용 255(LETHAL/unknown) 칸 수
    out['lethal_cells_within_0.5m_of_stall_start'] = int(sum(1 for dj in range(-10, 11) for di in range(-10, 11) if math.hypot(di, dj) <= 10 and (cost(1.02+di*res_, 5.94+dj*res_) or 0) >= 253))
    out['unknown_cells_within_0.5m_of_stall_start'] = int(sum(1 for dj in range(-10, 11) for di in range(-10, 11) if math.hypot(di, dj) <= 10 and cost(1.02+di*res_, 5.94+dj*res_) == 255))
open(sys.argv[1], 'x').write(json.dumps(out, indent=1, ensure_ascii=False)); print(json.dumps(out, indent=1, ensure_ascii=False))
