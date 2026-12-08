#!/usr/bin/env python3
"""[12-04] Gazebo 기동 한 번을 재는 시험(탐색·주행 없음). 사용: startup_trial.py <stack> <nav2 yaml> <결과 폴더> <준비 뒤 관찰 초>
기록: Nav2 활성 여부·시각, 안전 상태, 준비 뒤 래치, 센서 수신 최대 간격(벽시계), 모의 시간 비율, change_state 응답 실패 로그.
학습 메모: '준비 실패'도 결과다. 어떤 실행도 지우지 않고 result.json 한 개씩 남긴다.
"""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, String

STACK, NAV2, OUT, WATCH = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), float(sys.argv[4])
GZ = STACK.parent / 'gazebo'


def start(cmd, name):
    return subprocess.Popen(cmd, stdout=(OUT / (name + '.log')).open('x'), stderr=subprocess.STDOUT, start_new_session=True)


def stop(p):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def main():
    rclpy.init()
    node = rclpy.create_node('d28_startup_trial')
    stamps = {'scan': [], 'depth': [], 'odom': [], 'clock': []}
    status, latches = {}, []

    def on_status(m):
        d = json.loads(m.data)
        if d.get('state') == 'LATCHED' and status.get('state') != 'LATCHED':
            latches.append((time.time(), d.get('reasons')))
        status.update(d)

    node.create_subscription(String, '/safety/status', on_status, 10)
    node.create_subscription(LaserScan, '/scan', lambda m: stamps['scan'].append(time.monotonic()), qos_profile_sensor_data)
    node.create_subscription(PointCloud2, '/depth_obstacles/points', lambda m: stamps['depth'].append(time.monotonic()), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odometry/filtered', lambda m: stamps['odom'].append(time.monotonic()), 20)
    node.create_subscription(Clock, '/clock', lambda m: stamps['clock'].append((time.monotonic(), m.clock.sec + m.clock.nanosec * 1e-9)),
                             qos_profile_sensor_data)
    authority = node.create_publisher(Bool, '/safety/authority', 10)
    node.create_timer(0.1, lambda: authority.publish(Bool(data=True)))

    def spin(seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            rclpy.spin_once(node, timeout_sec=0.02)
        return until()

    procs, res = [], {}
    log = lambda: (OUT / 'stack.log').read_text(errors='replace')
    try:
        procs.append(start(['ros2', 'launch', str(GZ / 'gz_sensors.launch.py')], 'gazebo'))
        spin(60, lambda: len(stamps['scan']) > 5)
        t0 = time.monotonic()
        procs.append(start(['ros2', 'launch', str(STACK / 'launch/light_mapping.launch.py'), 'start_sensors:=false', 'camera:=true',
                            'icp:=true', 'nav2_params:=%s' % NAV2, 'use_sim_time:=true', 'publish_base_tf:=false', 'camera_x:=0.12',
                            'camera_z:=0.04', 'camera_pitch:=0.0', 'camera_roll:=0.0'], 'stack'))
        ready = spin(90, lambda: status.get('state') == 'NORMAL' and 'Managed nodes are active' in log())
        res.update(ready=bool(ready), ready_s=round(time.monotonic() - t0, 1), nav2_active='Managed nodes are active' in log(),
                   state_at_ready=status.get('state'), reasons_at_ready=status.get('reasons'))
        for k in stamps:
            del stamps[k][:]
        t1 = time.time()
        n_latch = len(latches)
        spin(WATCH if ready else 5)
        res['latched_before_ready'] = [r for _, r in latches[:n_latch]]
        res['latches_after_ready'] = [(round(t - t1, 1), r) for t, r in latches[n_latch:]]
        res['state_end'] = status.get('state')
        for k in ('scan', 'depth', 'odom'):
            s = stamps[k]
            res[k] = dict(n=len(s), max_gap_s=round(max((b - a for a, b in zip(s, s[1:])), default=-1), 3))
        c = stamps['clock']
        if len(c) > 1:
            res['rtf'] = round((c[-1][1] - c[0][1]) / (c[-1][0] - c[0][0]), 3)
            res['clock_max_gap_s'] = round(max(b[0] - a[0] for a, b in zip(c, c[1:])), 3)
        res['change_state_response_lost'] = [ln.split('failed to send response to ')[1].split()[0] for ln in log().splitlines()
                                             if 'failed to send response to ' in ln]
    finally:
        for p in reversed(procs):
            stop(p)
        res['middleware'] = os.environ.get('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp(default)')
        res['fastdds_profile'] = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '')
        (OUT / 'result.json').write_text(json.dumps(res, indent=1))
        print(OUT.name, json.dumps({k: res.get(k) for k in ('ready', 'ready_s', 'latches_after_ready', 'depth', 'scan', 'rtf')}), flush=True)
        node.destroy_node()
        rclpy.shutdown()


main()
