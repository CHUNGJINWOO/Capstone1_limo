#!/usr/bin/env python3
"""참값을 아는 합성 입력으로 두 EKF 설정을 비교한다: 정지·급가속·직진·급감속·회전·급회전정지·곡선·주행 중 입력 공백.

학습 메모
  * 두 ekf_node를 서로 다른 이름·출력 토픽으로 동시에 띄워 '같은 메시지'를 받게 한다(실행 시점 차이를 없앤다).
  * 입력 형식·공분산은 실차의 입력 관문과 같다(바퀴 vx·vy, IMU z 각속도). 잡음은 분산의 제곱근 크기의 정규분포(고정 난수).
  * 바퀴·IMU가 참 속도를 그대로 잰다고 가정한다 → 바퀴 미끄러짐·센서 지연 같은 실차 오차는 이 시험에 없다.
  * 공백 구간에서는 아무것도 보내지 않는다(속도 0을 지어내지 않는다).
사용: synth_ekf.py <결과 json>
"""
import json
import math
import os
import random
import signal
import subprocess
import sys
import time
from pathlib import Path

assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
import rclpy                                          # noqa: E402
from nav_msgs.msg import Odometry                     # noqa: E402
from sensor_msgs.msg import Imu                       # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'localization/ekf_gate'))
import ekf_input_gate_core as G                       # noqa: E402

CONFIGS = {'base': HERE / 'ekf_light_base.yaml', 'noaccel': HERE / 'ekf_light_noaccel.yaml'}
# (이름, 길이 s, 시작 vx, 끝 vx, 시작 wz, 끝 wz, 입력 있음) — 시작=끝이면 일정, 다르면 선형 변화. 급변은 다음 구간 시작값이 다른 것
PHASES = [
    ('정지', 4, 0, 0, 0, 0, True),
    ('급가속 0→0.15', 3, .15, .15, 0, 0, True),
    ('직진', 6, .15, .15, 0, 0, True),
    ('급감속 0.15→0', 4, 0, 0, 0, 0, True),
    ('완만가속', 3, 0, .15, 0, 0, True),
    ('직진2', 3, .15, .15, 0, 0, True),
    ('급정지2', 3, 0, 0, 0, 0, True),
    ('제자리 회전 0.5', 6, 0, 0, .5, .5, True),
    ('회전 급정지', 3, 0, 0, 0, 0, True),
    ('곡선', 6, .12, .12, -.35, -.35, True),
    ('곡선 뒤 정지', 3, 0, 0, 0, 0, True),
    ('한계 밖 급가속 0.5', 3, .5, .5, 0, 0, True),
    ('한계 밖 급감속', 4, 0, 0, 0, 0, True),
    ('주행 중 공백 전 직진', 4, .15, .15, 0, 0, True),
    ('공백(실제 로봇은 정지)', 10, 0, 0, 0, 0, False),
    ('공백 뒤 정지', 4, 0, 0, 0, 0, True),
    ('감속 중 공백 전', 2, .15, .02, 0, 0, True),
    ('감속 중 공백(실제 정지)', 10, 0, 0, 0, 0, False),
    ('마지막 정지', 3, 0, 0, 0, 0, True),
]


def main(out):
    rclpy.init()
    node = rclpy.create_node('synth_ekf_probe')
    po = node.create_publisher(Odometry, '/localization/odom_gated', 20)
    pi = node.create_publisher(Imu, '/localization/imu_gated', 20)
    got = {k: [] for k in CONFIGS}
    procs = []
    for name, yaml in CONFIGS.items():
        node.create_subscription(Odometry, f'/ekf_{name}/odometry',
                                 lambda m, n=name: got[n].append((time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y,
                                                                  2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w),
                                                                  m.twist.twist.linear.x, m.twist.twist.angular.z)), 100)
        # yaml의 노드 이름 키를 그대로 쓰려면 노드 이름이 같아야 한다 → 이름공간으로 가른다
        text = yaml.read_text().replace('ekf_filter_node:', f'/ekf_{name}/ekf_filter_node:')
        tmp = Path(out).with_suffix(f'.{name}.yaml')
        tmp.write_text(text)
        procs.append(subprocess.Popen(['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args', '-r', f'__ns:=/ekf_{name}',
                                       '-r', '__node:=ekf_filter_node', '--params-file', str(tmp), '-p', 'publish_tf:=false',
                                       '-r', 'odometry/filtered:=odometry'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                      start_new_session=True))
    rng = random.Random(20261203)
    truth, marks = [], []
    try:
        end = time.monotonic() + 15
        while time.monotonic() < end and not all(node.count_subscribers('/localization/odom_gated') >= 2 for _ in (0,)):
            rclpy.spin_once(node, timeout_sec=0.05)
        assert node.count_subscribers('/localization/odom_gated') >= 2, 'EKF 두 개가 구독하지 않음'
        x = y = th = 0.0
        t_next = time.monotonic()
        k = 0
        for name, dur, v0, v1, w0, w1, alive in PHASES:
            marks.append({'name': name, 't0': t_next, 'alive': alive})
            n = int(dur * 100)
            for i in range(n):
                while time.monotonic() < t_next:
                    rclpy.spin_once(node, timeout_sec=max(0.0, min(0.002, t_next - time.monotonic())))
                v, w = v0 + (v1 - v0) * i / n, w0 + (w1 - w0) * i / n
                x += v * math.cos(th + w * 0.005) * 0.01
                y += v * math.sin(th + w * 0.005) * 0.01
                th += w * 0.01
                truth.append((time.monotonic(), x, y, th, v, w))
                if alive:
                    stamp = node.get_clock().now().to_msg()
                    if k % 2 == 0:
                        o = Odometry()
                        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
                        o.twist.twist.linear.x = v + (rng.gauss(0, .005) if v else 0.0)
                        cov = [0.0] * 36
                        cov[0], cov[7] = G.WHEEL_VAR['vx'], G.WHEEL_VAR['vy']
                        for j in (14, 21, 28, 35):
                            cov[j] = 1.0
                        o.twist.covariance = cov
                        o.pose.pose.orientation.w = 1.0
                        po.publish(o)
                    m = Imu()
                    m.header.stamp, m.header.frame_id = stamp, 'base_footprint'
                    m.angular_velocity.z = w + rng.gauss(0, .004)
                    m.angular_velocity_covariance = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, G.IMU_WZ_VAR]
                    m.orientation_covariance[0] = m.linear_acceleration_covariance[0] = -1.0
                    m.orientation.w = 1.0
                    pi.publish(m)
                k += 1
                t_next += 0.01
            marks[-1]['t1'] = t_next
    finally:
        for p in procs:
            os.killpg(p.pid, signal.SIGINT)
        for p in procs:
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)

    def at(rows, t):
        prev = rows[0]
        for r in rows:
            if r[0] > t:
                break
            prev = r
        return prev

    def rel(a, b):                       # a 자세에서 본 b의 변위(앞, 옆, 회전)
        dx, dy = b[1] - a[1], b[2] - a[2]
        return (math.cos(a[3]) * dx + math.sin(a[3]) * dy, -math.sin(a[3]) * dx + math.cos(a[3]) * dy,
                math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3])))

    table = []
    for m in marks:
        tr = rel(at(truth, m['t0']), at(truth, m['t1']))
        row = {'phase': m['name'], 'truth_move_m': round(math.hypot(tr[0], tr[1]), 3), 'truth_yaw_rad': round(tr[2], 3)}
        for name, rows in got.items():
            seg = [r for r in rows if m['t0'] <= r[0] < m['t1']]
            if not seg:
                row[name] = None
                continue
            e = rel(at(rows, m['t0']), at(rows, m['t1']))
            final = at(truth, m['t1'] - 0.02)
            tv, tw = final[4], final[5]
            settle = None
            if m['alive']:               # 구간 시작 뒤 출력이 새 참 속도에 0.015 m/s·0.05 rad/s 안으로 머무는 때까지
                bad = [r[0] for r in seg if abs(r[4] - at(truth, r[0])[4]) > .015 or abs(r[5] - at(truth, r[0])[5]) > .05]
                settle = round((max(bad) - m['t0']) if bad else 0.0, 2)
            row[name] = {'pos_err_m': round(math.hypot(e[0] - tr[0], e[1] - tr[1]), 4),
                         'yaw_err_rad': round(abs(math.atan2(math.sin(e[2] - tr[2]), math.cos(e[2] - tr[2]))), 4),
                         'last_vx': round(seg[-1][4], 4), 'last_wz': round(seg[-1][5], 4), 'truth_end': [round(tv, 3), round(tw, 3)],
                         'max_vx': round(max(r[4] for r in seg), 4), 'min_vx': round(min(r[4] for r in seg), 4),
                         'settle_s': settle, 'samples': len(seg)}
        table.append(row)
    Path(out).write_text(json.dumps({'table': table}, ensure_ascii=False, indent=1))
    print(f'{"구간":22s} {"참 이동":>7s} | ' + ' | '.join(f'{n:^36s}' for n in got))
    for r in table:
        cells = []
        for n in got:
            c = r[n]
            cells.append('출력 없음' if c is None else f'pos {c["pos_err_m"]:.3f} yaw {c["yaw_err_rad"]:.3f} vx[{c["min_vx"]:+.3f},{c["max_vx"]:+.3f}] settle {c["settle_s"]}')
        print(f'{r["phase"]:22s} {r["truth_move_m"]:7.3f} | ' + ' | '.join(cells))
    node.destroy_node()
    rclpy.try_shutdown()


main(sys.argv[1])
