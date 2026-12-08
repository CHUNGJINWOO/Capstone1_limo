#!/usr/bin/env python3
"""[격리] 회전 검사 노드의 ROS 연동 시험: 가짜 scan·Depth·costmap·TF·명령 → /cmd_vel_checked.
두 대상: real(배포 형태, 실제 220° LiDAR 모양 스캔) / v360(시험 전용 가상 전방위, 양성 대조).
빈 수신을 성공으로 세지 않는다: '차단' 판정도 0 명령이 실제로 와야(5개 이상) PASS.
사용: e2e_guard.py <결과 폴더>
"""
import json
import math
import os
import signal
import struct
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.msg import Costmap
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_msgs.msg import TFMessage

HERE = Path(__file__).resolve().parents[1]
OUT = Path(sys.argv[1])
results = []


class World:
    def __init__(self, node):
        self.n = node
        self.base_fov = 110.0   # v360 대상에서는 197°(±180° 경계에 빔이 모자라지 않게)
        self.reset()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.scan = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.depth = node.create_publisher(PointCloud2, '/depth_obstacles/points', qos_profile_sensor_data)
        self.cost = node.create_publisher(Costmap, '/local_costmap/costmap_raw', latched)
        self.tf = node.create_publisher(TFMessage, '/tf', 100)
        self.tfs = node.create_publisher(TFMessage, '/tf_static', latched)
        self.cmd = node.create_publisher(Twist, '/cmd_vel_escape', 10)
        self.out, self.reasons = [], []
        node.create_subscription(Twist, '/cmd_vel_checked', lambda m: self.out.append((time.monotonic(), m.linear.x, m.angular.z)), 100)
        node.create_subscription(String, '/rotation_guard/status', lambda m: self.reasons.append(json.loads(m.data)['reason']), 100)
        node.create_timer(0.05, self.fast)
        node.create_timer(0.1, self.slow)

    def reset(self):
        self.v, self.w = 0.0, 0.45
        self.fov, self.fill, self.beams = self.base_fov, 3.0, {}
        self.on = dict(scan=True, depth=True, cost=True, tf=True, cmd=True)
        self.scan_lag = self.cost_lag = 0.0
        self.obst, self.dpts = [], []
        self.laser_x = 0.103

    def stamp(self, lag=0.0):
        ns = self.n.get_clock().now().nanoseconds - int(lag * 1e9)
        h = Header()
        h.stamp.sec, h.stamp.nanosec = divmod(ns, 1000000000)
        return h

    def static(self):
        out = []
        for parent, child, x in (('base_footprint', 'laser_link', self.laser_x), ('base_footprint', 'camera_link', 0.084)):
            t = TransformStamped(header=self.stamp(), child_frame_id=child)
            t.header.frame_id = parent
            t.transform.translation.x = x
            out.append(t)
        self.tfs.publish(TFMessage(transforms=out))

    def fast(self):
        if self.on['tf']:
            t = TransformStamped(header=self.stamp(), child_frame_id='base_footprint')
            t.header.frame_id = 'odom'
            self.tf.publish(TFMessage(transforms=[t]))
        if self.on['cmd']:
            m = Twist()
            m.linear.x, m.angular.z = self.v, self.w
            self.cmd.publish(m)

    def slow(self):
        if self.on['scan']:
            inc = 0.0158267
            amin = -math.radians(self.fov)
            n = int(round(2 * math.radians(self.fov) / inc)) + 1
            r = [self.fill] * n
            for x, y, value in self.beams.values():
                i = int(round((math.atan2(y, x - 0.103) - amin) / inc))
                if 0 <= i < n:
                    r[i] = math.hypot(x - 0.103, y) if value is None else value
            m = LaserScan(header=self.stamp(self.scan_lag), angle_min=amin, angle_max=amin + inc * (n - 1), angle_increment=inc,
                          range_min=0.01, range_max=64.0, ranges=r)
            m.header.frame_id = 'laser_link'
            self.scan.publish(m)
        if self.on['depth']:
            h = self.stamp()
            h.frame_id = 'base_footprint'
            self.depth.publish(point_cloud2.create_cloud_xyz32(h, [(x, y, 0.1) for x, y in self.dpts]))
        if self.on['cost']:
            c = Costmap(header=self.stamp(self.cost_lag))
            c.header.frame_id = 'odom'
            md = c.metadata
            md.resolution, md.size_x, md.size_y = 0.01, 200, 200
            md.origin.position.x = md.origin.position.y = -1.0
            data = [0] * 40000
            for x, y in self.obst:
                data[int((y + 1.0) / 0.01) * 200 + int((x + 1.0) / 0.01)] = 254
            c.data = data
            self.cost.publish(c)


def spin(node, sec):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def check(name, w, expect, reason_prefix=None, settle=0.8, hold=0.8):
    """expect: 'zero'(0 명령 수신) | 'pass'(입력 그대로) | 'silent'(수신 없음, 양성 대조가 앞에 있어야 의미)"""
    spin(w.n, settle)
    del w.out[:], w.reasons[:]
    spin(w.n, hold)
    got = [(round(v, 3), round(a, 3)) for _, v, a in w.out]
    if expect == 'silent':
        ok = not got
    else:
        want = (0.0, 0.0) if expect == 'zero' else (round(w.v, 3), round(w.w, 3))
        ok = len(got) >= 5 and all(g == want for g in got)
    if reason_prefix:
        ok = ok and bool(w.reasons) and all(r.startswith(reason_prefix) for r in w.reasons)
    results.append(dict(name=name, expect=expect, ok=bool(ok), n=len(got), outputs=sorted(set(got))[:4], reasons=sorted(set(w.reasons))))
    print('PASS' if ok else 'FAIL', name, len(got), sorted(set(w.reasons)), flush=True)


def run_target(node, w, target):
    script = HERE / 'rotation_guard_node.py' if target == 'real' else HERE / 'tests/virtual360_node.py'
    log = (OUT / f'node_{target}.log').open('x')
    p = subprocess.Popen([sys.executable, '-s', '-B', str(script)], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        w.base_fov = 110.0 if target == 'real' else 197.0
        w.reset()
        w.static()
        end = time.monotonic() + 20
        while time.monotonic() < end and not w.out:
            spin(node, 0.2)
        spin(node, 2.0)
        t = target + ' '
        if target == 'real':
            for wz in (0.45, -0.45):
                w.reset(); w.w = wz
                check(t + f'빈 방 제자리 회전 w={wz} → 후방 사각 차단', w, 'zero', 'block:unobserved_blind_angle')
            w.reset(); w.v, w.w = 0.1, 0.3
            check(t + '곡선 → 차단', w, 'zero', 'block:unobserved')
            w.reset(); w.v, w.w = 0.1, 0.0
            check(t + '직진은 그대로(양성 대조)', w, 'pass', 'pass:straight')
            w.reset(); w.v, w.w = -0.08, 0.0
            check(t + '후진 차단', w, 'zero', 'block:reverse')
        else:
            for wz in (0.45, -0.45):
                w.reset(); w.w = wz
                check(t + f'[양성] 빈 방 회전 w={wz} 통과', w, 'pass', 'pass:observed_free')
                w.beams = {'wall': (0.0, 0.165, None)}
                check(t + f'벽 근처(좌 5.5 cm, scan) w={wz} 차단', w, 'zero', 'block:obstacle')
                w.reset(); w.w = wz; w.obst = [(0.0, -0.165)]
                check(t + f'우측 장애물(costmap) w={wz} 차단', w, 'zero', 'block:obstacle_costmap')
                w.reset(); w.w = wz; w.obst = [(-0.17, 0.10 if wz < 0 else -0.10)]
                check(t + f'후방 모서리 장애물(costmap) w={wz} 차단', w, 'zero', 'block:obstacle_costmap')
            w.reset(); w.obst = [(x / 100, s * 0.165) for x in range(-60, 61, 2) for s in (1, -1)]
            check(t + '좁은 복도(폭 0.33) 회전 차단', w, 'zero', 'block:obstacle')
            w.reset(); w.obst = [(x / 100, 0.165) for x in range(-30, 20, 2)] + [(-0.20, y / 100) for y in range(-10, 17, 2)]
            check(t + '모서리(좌+후) 회전 차단', w, 'zero', 'block:obstacle')
            w.reset(); check(t + '[양성] 장애물 제거 후 통과', w, 'pass', 'pass')
            w.dpts = [(0.0, 0.165)]
            check(t + '회전 도중 Depth 장애물 출현 → 차단', w, 'zero', 'block:obstacle_depth', settle=0.35)
            w.reset(); w.beams = {'bad': (0.17, 0.12, 0.0)}
            check(t + '무효 거리(0) 표본 → 차단', w, 'zero', 'block:unobserved_invalid')
            w.reset(); w.cost_lag = 2.0
            check(t + '오래된 costmap → 차단', w, 'zero', 'block:costmap:STALE')
            w.reset(); w.on['cost'] = False
            check(t + 'costmap 끊김 → 차단', w, 'zero', 'block:costmap:STALE', settle=1.6)
            for key, reason, settle in (('scan', 'block:scan:STALE', 0.8), ('depth', 'block:depth:STALE', 1.0), ('tf', 'block:tf:STALE', 0.8)):
                w.reset(); w.on[key] = False
                check(t + f'{key} 단절 → 차단', w, 'zero', reason, settle=settle)
                w.reset()
                check(t + f'[양성] {key} 재연결 후 통과(관측 판정만; 위치·안전 잠금과 별개)', w, 'pass', 'pass')
            w.reset(); w.scan_lag = -0.5
            check(t + '미래 시각 scan → 차단', w, 'zero', 'block:scan:STALE')
            w.reset(); w.laser_x = 0.0; w.static()
            check(t + 'TF 오류(LiDAR 위치 불일치) → 차단', w, 'zero', 'block:tf:LASER_MISMATCH')
            w.reset(); w.static()
            check(t + '[양성] TF 정정 후 통과', w, 'pass', 'pass')
        w.reset(); w.on['cmd'] = False
        check(t + '상류 명령 끊김 → 출력 침묵(마지막 명령 반복 없음)', w, 'silent', settle=0.6)
        w.reset(); check(t + '[양성] 명령 재개', w, 'zero' if target == 'real' else 'pass')
        os.killpg(p.pid, signal.SIGKILL); p.wait(5)
        check(t + '노드 강제 종료 → 출력 침묵', w, 'silent', settle=0.4)
    finally:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)


def main():
    rclpy.init()
    node = rclpy.create_node('e2e_guard_harness')
    w = World(node)
    for target in ('real', 'v360'):
        run_target(node, w, target)
    n_ok = sum(r['ok'] for r in results)
    (OUT / 'result.json').write_text(json.dumps(dict(passed=n_ok, total=len(results), results=results), indent=1, ensure_ascii=False))
    print(f'{n_ok}/{len(results)} PASS')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if n_ok == len(results) else 1)


main()
