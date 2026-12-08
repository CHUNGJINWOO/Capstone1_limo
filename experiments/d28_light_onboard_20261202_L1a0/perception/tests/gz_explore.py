#!/usr/bin/env python3
"""[Claude-05 12-02] Gazebo(모의) 자동 맵핑: LiDAR에 보이는 높은 장애물·벽만 있는 방에서 통합 후보를 띄우고 explore_lite로 탐색한 뒤
지도를 저장한다. 시험 도구가 운영자로서 /safety/authority true 10 Hz를 낸다(출력은 잠금 /cmd_vel_locked → 모의 구동).
접촉·이동거리·래치·지도 증가·교착·저장을 기록한다. 사용: gz_explore.py <stack> <nav2 yaml> <run 폴더> <탐색 초>"""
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
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

STACK, NAV2, OUT, SECONDS = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), float(sys.argv[4])
PERC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(STACK / 'tests'))
import mock_world as M  # noqa: E402

HALF = {'sim': (0.145, 0.115), 'real': (0.161, 0.11)}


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


def main():
    rclpy.init()
    node = rclpy.create_node('d5_gz_explore')
    status, maps, latches = {}, [], []

    def on_status(m):
        d = json.loads(m.data)
        if d.get('state') == 'LATCHED' and status.get('state') != 'LATCHED':
            latches.append({'t': time.time(), 'reasons': d.get('reasons')})
        status.update(d, t=time.monotonic())

    node.create_subscription(String, '/safety/status', on_status, 10)
    node.create_subscription(OccupancyGrid, '/map', maps.append,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    authority = node.create_publisher(Bool, '/safety/authority', 10)
    node.create_timer(0.1, lambda: authority.publish(Bool(data=True)))

    def spin(seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            rclpy.spin_once(node, timeout_sec=0.05)
        return until()

    known = lambda: int((np.array(maps[-1].data) >= 0).sum()) if maps else 0
    procs, res = {}, {'stack': str(STACK), 'seconds_requested': SECONDS}
    try:
        procs['gazebo'] = start(['ros2', 'launch', str(PERC / 'gazebo/gz_sensors.launch.py')], 'gazebo')
        procs['truth'] = start([sys.executable, '-s', '-u', str(PERC / 'gazebo/truth_recorder.py'), str(STACK / 'tests'), str(OUT)], 'truth')
        if not spin(60, lambda: (OUT / 'world.csv').exists() and 'POSE' in (OUT / 'world.csv').read_text()):
            res['error'] = 'NO_GROUND_TRUTH'
            return res
        procs['stack'] = start(['ros2', 'launch', str(STACK / 'launch/light_mapping.launch.py'), 'start_sensors:=false', 'camera:=true',
                                'icp:=true', 'nav2_params:=%s' % NAV2, 'use_sim_time:=true', 'publish_base_tf:=false', 'camera_x:=0.12',
                                'camera_z:=0.04', 'camera_pitch:=0.0', 'camera_roll:=0.0'], 'stack')
        if not spin(90, lambda: status.get('state') == 'NORMAL' and maps):
            res['error'] = 'NOT_READY:%s %s' % (status.get('state'), status.get('reasons'))
            return res
        spin(8)
        k0, first, t0 = known(), len(rows()), time.time()
        procs['explore'] = start(['ros2', 'run', 'explore_lite', 'explore', '--ros-args', '--params-file',
                                  str(STACK / 'config/explore_light.yaml'), '-p', 'use_sim_time:=true'], 'explore')
        series, begin = [], time.monotonic()
        while time.monotonic() - begin < SECONDS:
            spin(5)
            series.append((round(time.monotonic() - begin), known(), status.get('state')))
            if time.monotonic() - status.get('t', 0) > 2.0:
                res['safety_silent'] = True
                break
        res['explore_seconds'] = round(time.monotonic() - begin, 1)
        part = rows()[first:]
        poses = [(float(r[0]), float(r[2]), float(r[3]), float(r[4])) for r in part if r[1] == 'POSE']
        contacts = sorted(float(r[0]) for r in part if r[1] != 'POSE')
        episodes = sum(1 for i, t in enumerate(contacts) if i == 0 or t - contacts[i - 1] > 1.0)
        pts = np.concatenate([np.linspace(a, b, int(math.dist(a, b) / 0.005) + 2) for a, b in M.SEGMENTS + M.LOW])
        gap = {k: 9.0 for k in HALF}
        for _, x, y, th in poses:
            d = pts - [x, y]
            bx, by = d[:, 0] * math.cos(th) + d[:, 1] * math.sin(th), -d[:, 0] * math.sin(th) + d[:, 1] * math.cos(th)
            for k, (hx, hy) in HALF.items():
                gap[k] = min(gap[k], float(np.hypot(np.maximum(np.abs(bx) - hx, 0), np.maximum(np.abs(by) - hy, 0)).min()))
        tail = [p for p in poses if p[0] >= poses[-1][0] - 40]
        length = lambda ps: round(sum(math.dist(a[1:3], b[1:3]) for a, b in zip(ps, ps[1:])), 2)
        res.update(contact_rows=len(contacts), contact_episodes=episodes, first_contact_s=round(contacts[0] - t0, 1) if contacts else None,
                   min_gap_m={k: round(v, 3) for k, v in gap.items()}, distance_m=length(poses), distance_last_40s_m=length(tail),
                   known_cells=[k0, known()], series=series,
                   latches=[{'at_s': round(l['t'] - t0, 1), 'reasons': l['reasons']} for l in latches])
        stop(procs.pop('explore'))
        spin(2)
        save = subprocess.run(['timeout', '30', 'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(OUT / 'map'), '--ros-args',
                               '-p', 'map_subscribe_transient_local:=true', '-p', 'save_map_timeout:=10.0', '-p', 'use_sim_time:=true'],
                              capture_output=True, text=True)
        (OUT / 'save.log').write_text(save.stdout + save.stderr)
        res['map_saved'] = save.returncode == 0 and (OUT / 'map.pgm').is_file() and (OUT / 'map.yaml').is_file()
        if res['map_saved']:
            raw = (OUT / 'map.pgm').read_bytes().split(b'\n', 4)
            res['saved_map_size'] = [ln.decode(errors='replace') for ln in raw[1:4] if len(ln) < 60]
            res['saved_map_bytes'] = (OUT / 'map.pgm').stat().st_size
        return res
    finally:
        for name in ('explore', 'stack', 'truth', 'gazebo'):
            stop(procs.get(name))
        log = (OUT / 'stack.log').read_text(errors='replace') if (OUT / 'stack.log').exists() else ''
        res['monitor_stops'] = log.count('Robot to stop due to')
        res['progress_failures'] = log.count('Failed to make progress')
        (OUT / 'result.json').write_text(json.dumps(res, indent=1))
        print(json.dumps({k: v for k, v in res.items() if k != 'series'}))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
