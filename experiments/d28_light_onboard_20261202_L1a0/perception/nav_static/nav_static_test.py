#!/usr/bin/env python3
"""[Claude-05 12-02 밤] 정적 지도 NAV 모드 Nav2 설정(config/nav2_light_nav.yaml) 격리 모의 시험.
오늘 저장한 H관 지도를 map_server+AMCL로 올리고, 같은 지도를 진짜 방으로 삼는 2D 모의 로봇(grid_mock.py)을 달린다.
순서: 초기 포즈(참값에 오차를 일부러 더함) → 목적지 도착(약 3 m) → 주행 중 취소(약 6 m) → 도착(약 5 m).
사용: nav_static_test.py <nav2 yaml> <map.yaml> <run 폴더> <repo d28 폴더>"""
import collections
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path as NavPath
from rclpy.action import ActionClient
from tf2_ros import Buffer, TransformException, TransformListener

NAV2, MAP, OUT, D28 = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), Path(sys.argv[4])
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from grid_mock import load_map  # noqa: E402

INIT_ERR = (0.12, -0.08, 0.10)       # 운영자 클릭 오차 흉내: x, y(m), yaw(rad)
GOAL_S = 90.0


def free_geometry():
    free, occ, res, origin = load_map(MAP)
    solid = ~free
    r = int(0.45 / res)
    near = np.zeros_like(solid)
    for dj in range(-r, r + 1):
        for di in range(-r, r + 1):
            if math.hypot(di, dj) <= r:
                near |= np.roll(np.roll(solid, dj, 0), di, 1)
    clear = free & ~near
    return clear, res, origin


def bfs(clear, start):
    dist = np.full(clear.shape, -1, int)
    dist[start] = 0
    q = collections.deque([start])
    while q:
        j, i = q.popleft()
        for dj, di in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = j + dj, i + di
            if 0 <= a < clear.shape[0] and 0 <= b < clear.shape[1] and clear[a, b] and dist[a, b] < 0:
                dist[a, b] = dist[j, i] + 1
                q.append((a, b))
    return dist


def choose(clear, res, origin):
    js, is_ = np.nonzero(clear)
    # 가장 큰 연결 영역의 중앙 부근에서 시작
    seed = (int(np.median(js)), int(np.median(is_)))
    if not clear[seed]:
        k = int(np.argmin((js - seed[0]) ** 2 + (is_ - seed[1]) ** 2))
        seed = (int(js[k]), int(is_[k]))
    d = bfs(clear, seed)
    reach = d >= 0
    goals = []
    for target in (3.0, 6.0, 5.0):
        band = np.argwhere(reach & (np.abs(d * res - target) < 0.2))
        if not len(band):
            return None
        goals.append(tuple(band[len(band) // 2]))
    cell = lambda c: (origin[0] + (c[1] + 0.5) * res, origin[1] + (c[0] + 0.5) * res)
    return cell(seed), [cell(g) for g in goals], int(reach.sum()), len(js)


def yaw_q(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def rows(name='world.csv'):
    return [r.split(',') for r in (OUT / name).read_text().split('\n')[:-1]]


def stop(p):
    if p and p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def main():
    clear, res, origin = free_geometry()
    picked = choose(clear, res, origin)
    result = {'map': str(MAP), 'nav2': NAV2.name, 'init_error_injected': INIT_ERR}
    if not picked:
        result['error'] = 'NO_GOALS_IN_MAP'
        return result
    start, goals, reach_cells, clear_cells = picked
    yaw0 = math.atan2(goals[0][1] - start[1], goals[0][0] - start[0])
    result.update(start=[round(start[0], 2), round(start[1], 2), round(yaw0, 2)], goals=[[round(a, 2), round(b, 2)] for a, b in goals],
                  free_clear_cells=clear_cells, reachable_cells=reach_cells)
    rclpy.init()
    node = rclpy.create_node('nav_static_test')
    tf = Buffer()
    TransformListener(tf, node)
    amcl = []
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: amcl.append((time.monotonic(), m)), 10)
    init_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')

    def spin(seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            rclpy.spin_once(node, timeout_sec=0.05)
        return until()

    def truth():
        r = [x for x in rows() if x[1] == 'POSE'][-1]
        return float(r[2]), float(r[3]), float(r[4]), float(r[5]), float(r[6])

    def est():
        try:
            t = tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    procs = {}
    try:
        procs['mock'] = subprocess.Popen([sys.executable, '-s', '-u', str(HERE / 'grid_mock.py'), str(MAP), str(OUT), str(start[0]), str(start[1]), str(yaw0)],
                                         stdout=(OUT / 'mock.log').open('x'), stderr=subprocess.STDOUT, start_new_session=True)
        procs['stack'] = subprocess.Popen(['ros2', 'launch', str(HERE / 'nav_static_test.launch.py'), f'nav2_params:={NAV2}', f'map:={MAP}',
                                           f'ekf_params:={D28 / "config/ekf_light.yaml"}', f'repo_d28:={D28}', f'amcl_yaml:={OUT / "amcl.yaml"}'],
                                          stdout=(OUT / 'stack.log').open('x'), stderr=subprocess.STDOUT, start_new_session=True)
        # 순서 확인 사항: AMCL은 초기 포즈를 받기 전에는 map→odom을 내지 않아 전역 costmap(planner_server)의 활성화가 그때까지 기다린다.
        # 그래서 초기 포즈를 먼저(반복) 발행하고, 그 뒤 Nav2 활성 확인을 한다. 활성까지 걸린 시간도 기록한다.
        px, py, pyaw = start[0] + INIT_ERR[0], start[1] + INIT_ERR[1], yaw0 + INIT_ERR[2]
        delay = float(os.environ.get('D5_INIT_DELAY_S', '0'))
        if delay:  # 초기 포즈를 늦게 주는 시험: 그동안 15 s마다 Nav2 활성 상태를 읽는다(읽기 전용 서비스 호출)
            result['init_delay_s'] = delay
            result['pre_pose_samples'] = []
            tw = time.monotonic()
            while time.monotonic() - tw < delay:
                c = subprocess.run([sys.executable, '-s', '-B', str(HERE.parent / 'integration/nav2_bringup_check.py'), '4'], capture_output=True, text=True)
                try:
                    j = json.loads(c.stdout.strip().splitlines()[-1])
                except (ValueError, IndexError):
                    j = {'raw': c.stdout.strip()[-200:]}
                result['pre_pose_samples'].append({'t_s': round(time.monotonic() - tw), 'ok': j.get('ok'), 'is_active': j.get('is_active'), 'nodes': j.get('nodes')})
                spin(max(0.0, 15.0 - 4.0))
        t0 = time.monotonic()
        while time.monotonic() - t0 < 40 and not amcl:
            m = PoseWithCovarianceStamped()
            m.header.frame_id, m.header.stamp = 'map', node.get_clock().now().to_msg()
            m.pose.pose.position.x, m.pose.pose.position.y = px, py
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = yaw_q(pyaw)
            m.pose.covariance[0] = m.pose.covariance[7] = 0.25
            m.pose.covariance[35] = 0.07
            init_pub.publish(m)
            spin(1.0, lambda: bool(amcl))
        result['amcl_first_pose_s'] = None if not amcl else round(amcl[-1][0] - t0, 1)
        chk = subprocess.run([sys.executable, '-s', '-B', str(HERE.parent / 'integration/nav2_bringup_check.py'), '90'], capture_output=True, text=True)
        result['bringup_check'] = {'rc': chk.returncode, 'out': chk.stdout.strip()[-300:], 'seconds_after_first_amcl_pose': round(time.monotonic() - t0, 1)}
        if chk.returncode:
            result['error'] = 'NAV2_NOT_ACTIVE'
            return result
        spin(3.0)
        tx, ty, tyaw, _, _ = truth()
        e = est()
        result['initial_localization'] = {'truth': [round(tx, 3), round(ty, 3), round(tyaw, 3)],
                                          'est': None if e is None else [round(v, 3) for v in e],
                                          'xy_error_m': None if e is None else round(math.hypot(e[0] - tx, e[1] - ty), 3),
                                          'yaw_error_rad': None if e is None else round(abs((e[2] - tyaw + math.pi) % (2 * math.pi) - math.pi), 3)}
        if not client.wait_for_server(timeout_sec=20):
            result['error'] = 'NO_ACTION_SERVER'
            return result
        result['legs'] = []
        for n, (goal, cancel_at) in enumerate(zip(goals, (None, 4.0, None)), 1):
            leg = {'leg': n, 'goal': [round(goal[0], 2), round(goal[1], 2)], 'cancel_after_s': cancel_at}
            result['legs'].append(leg)
            first = len(rows())
            here = truth()
            yaw = math.atan2(goal[1] - here[1], goal[0] - here[0])
            g = NavigateToPose.Goal()
            g.pose.header.frame_id = 'map'
            g.pose.pose.position.x, g.pose.pose.position.y = goal
            g.pose.pose.orientation.z, g.pose.pose.orientation.w = yaw_q(yaw)
            t0 = time.monotonic()
            sent = client.send_goal_async(g)
            spin(5, sent.done)
            if not sent.done() or not sent.result().accepted:
                leg['outcome'] = 'REJECTED'
                continue
            handle = sent.result()
            done = handle.get_result_async()
            if cancel_at:
                # 로봇이 이 구간 시작점에서 0.5 m 이상 '이동'(병진)했을 때 취소한다(회전 중 취소와 구분). 최대 40 s.
                x0, y0 = here[0], here[1]
                spin(40.0, lambda: done.done() or math.hypot(truth()[0] - x0, truth()[1] - y0) >= 0.5)
                leg['moved_before_cancel_m'] = round(math.hypot(truth()[0] - x0, truth()[1] - y0), 2)
                leg['speed_at_cancel'] = [round(v, 3) for v in truth()[3:5]]
                tc = time.monotonic()
                tcw = time.time()
                cancel = handle.cancel_goal_async()
                spin(10, lambda: done.done() and cancel.done())
                leg['cancel_response_s'] = round(time.monotonic() - tc, 2)
                leg['_tcw'] = tcw
            else:
                spin(GOAL_S, done.done)
            if done.done():
                leg['outcome'] = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(done.result().status, str(done.result().status))
            else:
                leg['outcome'] = 'TIMEOUT'
                c = handle.cancel_goal_async()
                spin(5, c.done)
            leg['seconds'] = round(time.monotonic() - t0, 1)
            spin(1.5)
            if '_tcw' in leg:  # 취소 요청부터 실제 속도(참값)가 0이 되기까지(기록 100 ms 간격)
                after = [r for r in rows()[first:] if r[1] == 'POSE' and float(r[0]) >= leg['_tcw']]
                still = next((float(r[0]) - leg['_tcw'] for r in after if abs(float(r[5])) < 0.005 and abs(float(r[6])) < 0.005), None)
                leg['seconds_until_stopped_after_cancel'] = None if still is None else round(still, 2)
                leg['speed_samples_after_cancel'] = [round(float(r[5]), 3) for r in after[:6]]
                leg.pop('_tcw')
            tx, ty, tyaw, vx, wz = truth()
            e = est()
            rr = rows()[first:]
            leg['truth_goal_error_m'] = round(math.hypot(tx - goal[0], ty - goal[1]), 3)
            leg['amcl_vs_truth_xy_m'] = None if e is None else round(math.hypot(e[0] - tx, e[1] - ty), 3)
            leg['amcl_vs_truth_yaw_rad'] = None if e is None else round(abs((e[2] - tyaw + math.pi) % (2 * math.pi) - math.pi), 3)
            leg['collisions'] = sum(1 for r in rr if r[1] == 'COLLISION')
            leg['final_speed'] = [round(vx, 3), round(wz, 3)]
            pts = [(float(r[2]), float(r[3])) for r in rr if r[1] == 'POSE']
            leg['path_m'] = round(sum(math.dist(a, b) for a, b in zip(pts, pts[1:])), 2)
        return result
    finally:
        for name in ('stack', 'mock'):
            stop(procs.get(name))
        log = (OUT / 'stack.log').read_text(errors='replace') if (OUT / 'stack.log').exists() else ''
        result['monitor_stops'] = log.count('Robot to stop due to')
        result['progress_failures'] = log.count('Failed to make progress')
        result['replans_preempt'] = log.count('Received goal preemption')
        (OUT / 'result.json').write_text(json.dumps(result, indent=1, ensure_ascii=False))
        print(json.dumps(result, ensure_ascii=False))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
