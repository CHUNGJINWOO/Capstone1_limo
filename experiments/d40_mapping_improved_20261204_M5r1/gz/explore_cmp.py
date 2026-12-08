#!/usr/bin/env python3
"""[12-03 explore_fix] 격리 Gazebo 폐루프 탐색 비교. perception/tests/gz_explore.py(Claude-05)의 사본에 지표를 더했다.
시험 도구가 운영자로서 /safety/authority true 10 Hz를 낸다(출력은 잠금 /cmd_vel_locked → 모의 구동). 실차와 무관.
사용: explore_cmp.py <stack> <nav2 yaml> <explore yaml> <run 폴더> <최대 초>

학습 메모
  * 지표는 가능한 한 '구현에 의존하지 않는' 값으로 잰다: 위치·충돌은 Gazebo 참값, 목표 변화는 계획 경로(/plan)의 끝점,
    복구·진행 실패는 Nav2 로그. 그래서 세 구성(기존·설정·설정+코드)에 같은 자를 댄다.
  * 성공을 비어 있는 데이터로 세지 않는다: 참값·지도·준비가 없으면 error로 끝낸다.
"""
import json
import math
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

STACK, NAV2, EXPLORE, OUT, SECONDS = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), Path(sys.argv[4]), float(sys.argv[5])
# [d40] 모의 세계·참값 기록기는 12-03 원본 폴더의 것을 읽어 쓴다. 이 사본은 launch 추가 인자와 후진·회전 한도 지표만 더했다.
HERE = Path(os.environ['D40_GZSRC'])
sys.path.insert(0, str(STACK / 'tests'))
import mock_world as M  # noqa: E402

HALF = (0.161, 0.11)


def start(cmd, name):
    return subprocess.Popen(cmd, stdout=(OUT / (name + '.log')).open('x'), stderr=subprocess.STDOUT, start_new_session=True)


def stop(p):
    if p and p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def rows():
    return [r.split(',') for r in (OUT / 'world.csv').read_text().split('\n')[:-1]]


def param(spin, node, name):
    # 학습 메모: 조회를 기다리는 동안에도 spin해야 한다. subprocess.run으로 막으면 권한 신호가 끊겨 안전 래치(authority:LOST)가 걸린다
    # (smoke_A1에서 시험 도구 때문에 실제로 걸림).
    p = subprocess.Popen(['timeout', '15', 'ros2', 'param', 'get', node, name], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    spin(20, lambda: p.poll() is not None)
    out, err = p.communicate(timeout=5)
    return out.strip() or ('ERR ' + err.strip()[:120])


def main():
    rclpy.init()
    node = rclpy.create_node('d12_explore_cmp')
    status, maps, latches, plans, nav_cmd, out_cmd = {}, [], [], [], [], []

    def on_status(m):
        d = json.loads(m.data)
        if d.get('state') == 'LATCHED' and status.get('state') != 'LATCHED':
            latches.append({'t': time.time(), 'reasons': d.get('reasons')})
        status.update(d, t=time.monotonic())

    def on_plan(m):
        if m.poses:
            p = m.poses[-1].pose.position
            plans.append((time.time(), p.x, p.y))

    node.create_subscription(String, '/safety/status', on_status, 10)
    backoffs = []
    node.create_subscription(String, '/safety/backoff_report', lambda m: backoffs.append(dict(json.loads(m.data), t=time.time())), 10)
    node.create_subscription(OccupancyGrid, '/map', maps.append,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(NavPath, '/plan', on_plan, 10)
    node.create_subscription(Twist, '/cmd_vel_nav', lambda m: nav_cmd.append((time.time(), m.linear.x, m.angular.z)), 50)
    node.create_subscription(Twist, '/cmd_vel_locked', lambda m: out_cmd.append((time.time(), m.linear.x, m.angular.z)), 100)
    authority = node.create_publisher(Bool, '/safety/authority', 10)
    node.create_timer(0.1, lambda: authority.publish(Bool(data=True)))

    def spin(seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            rclpy.spin_once(node, timeout_sec=0.05)
        return until()

    def known():
        return int((np.array(maps[-1].data) >= 0).sum()) if maps else 0

    done_words = ('No frontiers found', 'All frontiers traversed', '탐색 종료')

    def completed():
        p = OUT / 'explore.log'
        return p.exists() and any(w in p.read_text(errors='replace') for w in done_words)

    procs, res = {}, {'nav2': NAV2.name, 'explore': EXPLORE.name, 'map': os.environ.get('D12_MAP') or 'room',
                      'deadband': float(os.environ.get('D12_DEADBAND', '0.2')), 'seconds_requested': SECONDS}
    try:
        res['explore_prefix'] = subprocess.run(['ros2', 'pkg', 'prefix', 'explore_lite'], capture_output=True, text=True).stdout.strip()
        procs['gazebo'] = start(['ros2', 'launch', str(HERE / 'gz_sensors.launch.py')], 'gazebo')
        procs['truth'] = start([sys.executable, '-s', '-u', str(HERE / 'truth_recorder.py'), str(STACK / 'tests'), str(OUT)], 'truth')
        if not spin(60, lambda: (OUT / 'world.csv').exists() and 'POSE' in (OUT / 'world.csv').read_text()):
            res['error'] = 'NO_GROUND_TRUTH'
            return res
        procs['stack'] = start(['ros2', 'launch', str(STACK / 'launch/light_mapping.launch.py'), 'start_sensors:=false', 'camera:=true',
                                'icp:=true', 'nav2_params:=%s' % NAV2, 'use_sim_time:=true', 'publish_base_tf:=false', 'camera_x:=0.12',
                                'camera_z:=0.04', 'camera_pitch:=0.0', 'camera_roll:=0.0', *os.environ.get('D40_EXTRA', '').split()], 'stack')
        active = lambda: 'Managed nodes are active' in (OUT / 'stack.log').read_text(errors='replace')
        # 학습 메모: 안전 노드가 NORMAL이어도 Nav2 lifecycle 기동이 멈출 수 있다(smoke_B1: planner_server 설정에서 정지). 그런 실행은 비교에 넣지 않는다.
        if not spin(90, lambda: status.get('state') == 'NORMAL' and maps and active()):
            res['error'] = 'NOT_READY:%s %s nav2_active=%s' % (status.get('state'), status.get('reasons'), active())
            return res
        spin(10)
        k0, first, t0 = known(), len(rows()), time.time()
        del plans[:], nav_cmd[:], out_cmd[:]
        procs['explore'] = start(['ros2', 'run', 'explore_lite', 'explore', '--ros-args', '--params-file', str(EXPLORE),
                                  '-p', 'use_sim_time:=true'], 'explore')
        begin = time.monotonic()
        spin(12)
        res['params'] = {n: param(spin, node_name, n) for node_name, n in (
            ('/explore_node', 'planner_frequency'), ('/explore_node', 'goal_persistence'),
            ('/controller_server', 'FollowPath.max_angular_accel'), ('/controller_server', 'progress_checker.plugin'),
            ('/bt_navigator', 'default_nav_to_pose_bt_xml'), ('/velocity_smoother', 'max_accel'))}
        series = []
        while time.monotonic() - begin < SECONDS:
            spin(5)
            series.append((round(time.monotonic() - begin), known(), status.get('state')))
            if time.monotonic() - status.get('t', 0) > 8.0:
                res['safety_silent'] = True
                break
            if completed():
                spin(3)
                break
        res['explore_seconds'] = round(time.monotonic() - begin, 1)
        res['completed'] = completed()
        t1 = time.time()
        part = rows()[first:]
        poses = [(float(r[0]), float(r[2]), float(r[3]), float(r[4])) for r in part if r[1] == 'POSE']
        contacts = sorted(float(r[0]) for r in part if r[1] != 'POSE')
        res['contact_episodes'] = sum(1 for i, t in enumerate(contacts) if i == 0 or t - contacts[i - 1] > 1.0)
        pts = np.concatenate([np.linspace(a, b, int(math.dist(a, b) / 0.005) + 2) for a, b in M.SEGMENTS + M.LOW])
        gap = 9.0
        for _, x, y, th in poses:
            d = pts - [x, y]
            bx, by = d[:, 0] * math.cos(th) + d[:, 1] * math.sin(th), -d[:, 0] * math.sin(th) + d[:, 1] * math.cos(th)
            gap = min(gap, float(np.hypot(np.maximum(np.abs(bx) - HALF[0], 0), np.maximum(np.abs(by) - HALF[1], 0)).min()))
        res['min_gap_m'] = round(gap, 3)
        # 1 s 칸: 이동·정지·제자리 회전
        wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
        sec = {}
        for a, b in zip(poses, poses[1:]):
            s = sec.setdefault(int(a[0] - t0), [0.0, 0.0, 0.0])
            s[0] += math.dist(a[1:3], b[1:3])
            s[1] += abs(wrap(b[3] - a[3]))
            s[2] += wrap(b[3] - a[3])
        res['distance_m'] = round(sum(s[0] for s in sec.values()), 2)
        res['mean_speed'] = round(res['distance_m'] / max(1, len(sec)), 4)
        res['still_ratio'] = round(sum(s[0] < .02 and s[1] < .08 for s in sec.values()) / max(1, len(sec)), 3)
        res['rotate_only_ratio'] = round(sum(s[0] < .02 and s[1] >= .08 for s in sec.values()) / max(1, len(sec)), 3)
        win = [list(sec.values())[i:i + 30] for i in range(0, len(sec) - 29, 30)]
        res['windows30'] = len(win)
        heading_only = 0
        for i in range(0, len(poses) - 300, 300):   # 약 30 s(10 Hz): 순이동 1 m 미만이면서 회전 누적이 2π를 넘는 창
            seg = poses[i:i + 300]
            if math.dist(seg[0][1:3], seg[-1][1:3]) < 1.0 and sum(abs(wrap(b[3] - a[3])) for a, b in zip(seg, seg[1:])) > 2 * math.pi:
                heading_only += 1
        res['wasted_spin_windows'] = heading_only
        # 제자리 회전 명령의 성공·실패(1 s 칸)
        ok = bad = 0
        by_sec = {}
        for t, v, w in nav_cmd:
            by_sec.setdefault(int(t - t0), []).append((v, w))
        for k, c in by_sec.items():
            if len(c) >= 5 and all(abs(v) < .01 for v, _ in c) and np.mean([abs(w) for _, w in c]) > .05 and k + 1 in sec and k in sec:
                if sec[k][1] + sec[k + 1][1] > 0.05:
                    ok += 1
                else:
                    bad += 1
        res['rotate_cmd_ok'], res['rotate_cmd_fail'] = ok, bad
        res['max_out_wz'] = round(max((abs(w) for _, _, w in out_cmd), default=0), 3)
        res['min_out_vx'] = round(min((v for _, v, _ in out_cmd), default=0), 3)
        # 목표: 계획 끝점의 변화
        goals = []
        for t, x, y in plans:
            if not goals or math.dist(goals[-1][1:], (x, y)) > 0.3:
                goals.append((t, x, y))
        big = []
        for g in goals:
            if not big or math.dist(big[-1][1:], g[1:]) > 1.0:
                big.append(g)
        res['goal_changes_03m'] = max(0, len(goals) - 1)
        res['goal_changes_1m'] = max(0, len(big) - 1)
        res['aba_returns_45s'] = sum(math.dist(a[1:], c[1:]) < .5 and c[0] - a[0] < 45 for a, b, c in zip(big, big[1:], big[2:]))
        res['map_cells'] = [k0, known()]
        res['map_area_m2'] = round(known() * (maps[-1].info.resolution ** 2), 2)
        res['area_rate_m2_per_min'] = round((known() - k0) * maps[-1].info.resolution ** 2 / max(1.0, res['explore_seconds']) * 60, 2)
        res['series'] = series
        res['latches'] = [{'at_s': round(l['t'] - t0, 1), 'reasons': l['reasons']} for l in latches if l['t'] <= t1]
        stop(procs.pop('explore'))
        spin(2)
        save = subprocess.run(['timeout', '30', 'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(OUT / 'map'), '--ros-args',
                               '-p', 'map_subscribe_transient_local:=true', '-p', 'save_map_timeout:=10.0', '-p', 'use_sim_time:=true'],
                              capture_output=True, text=True)  # 탐색 종료·지표 계산 뒤라 이 대기 중의 래치는 지표에 넣지 않는다
        res['map_saved'] = save.returncode == 0 and (OUT / 'map.pgm').is_file()
        return res
    finally:
        for name in ('explore', 'stack', 'truth', 'gazebo'):
            stop(procs.get(name))
        log = (OUT / 'stack.log').read_text(errors='replace') if (OUT / 'stack.log').exists() else ''
        for key, word in (('monitor_stops', 'Robot to stop due to'), ('progress_failures', 'Failed to make progress'),
                          ('plan_failures', 'failed to generate a valid path'), ('spin', 'Running spin'), ('backup', 'Running backup'),
                          ('wait', 'Running wait'), ('clear_global', 'clear entirely the global_costmap'),
                          ('escape_pass', '회전 탈출 통과'), ('escape_budget', '회전 탈출 한도 소진')):
            res[key] = log.count(word)
        failed = [tuple(map(float, m)) for m in re.findall(r'failed to generate a valid path to \((-?[\d.]+), (-?[\d.]+)\)', log)]
        uniq = []
        for p in failed:
            if not any(math.dist(p, q) < .4 for q in uniq):
                uniq.append(p)
        res['unreachable_unique'], res['unreachable_repeats'] = len(uniq), len(failed) - len(uniq)
        res['backoffs'] = backoffs
        (OUT / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
        print(json.dumps({k: v for k, v in res.items() if k != 'series'}, ensure_ascii=False))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
