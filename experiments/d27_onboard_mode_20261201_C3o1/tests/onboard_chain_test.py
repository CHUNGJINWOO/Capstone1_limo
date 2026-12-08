#!/usr/bin/env python3
"""온보드 정지 사슬의 격리 시험: 모의 명령 → nav2_collision_monitor → Safety Gate → /cmd_vel_locked.

학습 메모
  * 센서·odom·TF는 모두 이 시험이 만드는 가짜 값이다. 실차·Gazebo 검증이 아니다.
  * 모의 odom은 Gate 출력 속도를 그대로 되돌려 준다(그래야 STALL 판정이 끼어들지 않는다).
  * 장면마다 두 프로세스를 새로 띄운다(Gate의 고장 래치가 다음 장면에 남지 않게).
  * 출발 전에 'Gate NORMAL'과 '실제로 속도가 나옴'을 확인하지 못하면 PASS가 아니라 INVALID다(빈 결과 ≠ 성공).
사용: run_isolated.sh <새 실행 폴더> (직접 실행하지 말 것: 격리 환경 변수가 필요하다)
"""
import json
import math
import os
import signal
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Float32MultiArray, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parents[1]
# LIMO에 배포한 v6s1 Gate와 바이트가 같은 사본(sha256 892a8ea2…)을 읽기 전용으로 쓴다. r01~r03은 다른 판(d15, c52525a5…)이었다.
GATE = ROOT / 'experiments/d26_wifi_clock_20261201_C3w1/integ/field/bundle_v6w1/cmp/edge_real_bundle_v6s1/candidate/safety/stall_detector_node.py'
CMD_VX = 0.15
CMD_WZ = 0.15                 # 회전 성분도 함께 명령한다(전진만 멈추고 회전이 남는 경우를 잡기 위해)
# 고장 장면에서 Gate가 보고해야 하는 사유의 앞부분. 다른 이유로 0이 된 것을 PASS로 세지 않는다.
EXPECTED_REASON = {'scan_lost': 'scan:', 'scan_old_stamp': 'scan:STAMP_OLD', 'odom_lost': 'lidar_odom:',
                   'tf_lost': 'tf:odom', 'depth_lost': 'depth'}
HEALTHY = dict(scan=True, odom=True, tf=True, cmd=True, depth=True, obstacle=False, depth_obstacle=False, old_stamp=False)


class Rig(Node):
    def __init__(self):
        super().__init__('onboard_test_rig')
        self.flags = dict(HEALTHY)
        self.cmd_vx = 0.0
        self.x = 0.0
        self.gate_vx = 0.0
        self.gate_wz = 0.0
        self.cmd_wz = 0.0
        self.log = {'gate': [], 'monitor': []}
        self.gate_state = None
        self.gate_status = {}
        p = self.create_publisher
        self.p_scan = p(LaserScan, '/scan', qos_profile_sensor_data)
        self.p_odom = p(Odometry, '/odom', 20)
        self.p_lo = p(Odometry, '/odometry/lidar_odom', 20)
        self.p_est = p(Odometry, '/odom_nav2', 20)
        self.p_diag = p(Float32MultiArray, '/diagnostics/f4_latency', 10)
        self.p_cmd = p(Twist, '/cmd_vel_pre_monitor', 10)
        self.p_ds = p(String, '/auto_mapping/depth_status', 10)
        self.p_dp = p(PointCloud2, '/depth_obstacles/points', qos_profile_sensor_data)
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        st = []
        for child, z in (('laser_link', 0.11), ('base_link', 0.15)):
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = 'base_footprint', child
            t.transform.translation.z, t.transform.rotation.w = z, 1.0
            st.append(t)
        self.static.sendTransform(st)
        self.create_subscription(Twist, '/cmd_vel_locked', self.on_gate, 50)
        self.create_subscription(Twist, '/cmd_vel_raw', lambda m: self.log['monitor'].append((time.monotonic(), max(abs(m.linear.x), abs(m.angular.z)))), 50)
        self.create_subscription(String, '/stall_detector/status_json', self.on_status, 20)
        self.n = 0
        self.create_timer(0.05, self.tick)

    def on_gate(self, m):
        self.gate_vx, self.gate_wz = m.linear.x, m.angular.z
        # 기록값은 전진·회전 중 큰 쪽의 크기: 둘 다 0이어야 '정지'다.
        self.log['gate'].append((time.monotonic(), max(abs(m.linear.x), abs(m.angular.z))))

    def on_status(self, m):
        try:
            self.gate_status = json.loads(m.data)
            self.gate_state = self.gate_status.get('state_name') or self.gate_status.get('state')
        except ValueError:
            pass

    def tick(self):
        f = self.flags
        self.n += 1
        now = self.get_clock().now()
        stamp = now.to_msg()
        # 오래된 stamp 장면: 메시지는 계속 오지만 측정 시각이 2초 전이다.
        sstamp = rclpy.time.Time(nanoseconds=now.nanoseconds - 2_000_000_000).to_msg() if f['old_stamp'] else stamp
        self.x += self.gate_vx * 0.05
        if f['tf']:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'odom', 'base_footprint'
            t.transform.translation.x, t.transform.rotation.w = self.x, 1.0
            self.tf.sendTransform(t)
        if f['odom']:
            for pub in (self.p_odom, self.p_lo, self.p_est):
                o = Odometry()
                o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
                o.pose.pose.position.x, o.pose.pose.orientation.w = self.x, 1.0
                o.twist.twist.linear.x = self.gate_vx
                o.twist.twist.angular.z = self.gate_wz
                pub.publish(o)
            self.p_diag.publish(Float32MultiArray(data=[5.0, 5.0, 10.0, 220.0, 0.0, 0.0, 240.0, 0.9, 0.01, 0.02, 244.0]))
        if f['scan'] and self.n % 2 == 0:                      # 10 Hz
            s = LaserScan()
            s.header.stamp, s.header.frame_id = sstamp, 'laser_link'
            s.angle_min, s.angle_max, s.angle_increment = -math.pi, math.pi, math.radians(1.0)
            s.range_min, s.range_max, s.scan_time = 0.05, 12.0, 0.1
            r = [3.0] * 361
            if f['obstacle']:
                for i in range(170, 191):                      # 정면 ±10도에 0.25 m 장애물
                    r[i] = 0.25
            s.ranges = r
            self.p_scan.publish(s)
        if f['depth'] and self.n % 2 == 0:
            self.p_ds.publish(String(data=json.dumps({'state': 'ready', 'code': 'DEPTH_READY'})))
            d = 0.25 if f['depth_obstacle'] else 3.0
            pts = [(d, y * 0.01, 0.10) for y in range(-5, 6)]
            c = PointCloud2()
            c.header.stamp, c.header.frame_id = stamp, 'base_footprint'
            c.height, c.width, c.point_step = 1, len(pts), 12
            c.row_step, c.is_dense = 12 * len(pts), True
            c.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
            c.data = b''.join(struct.pack('<fff', *q) for q in pts)
            self.p_dp.publish(c)
        if f['cmd']:
            tw = Twist()
            tw.linear.x, tw.angular.z = self.cmd_vx, self.cmd_wz
            self.p_cmd.publish(tw)


def wait(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def start(cmd, log):
    # 새 세션(프로세스 그룹)으로 띄워, 끝낼 때 이 시험이 만든 것만 정확히 끈다.
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(6)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(3)
    return proc.returncode


def gate_cmd(depth_mode):
    params = {'enabled': 'true', 'enable_auto_reverse': 'false', 'enable_auto_rotate_recovery': 'false',
              'require_operator_unlatch': 'true', 'latch_safety_faults': 'true', 'depth_mode': depth_mode,
              'estimator_odom_topic': '/odom_nav2', 'check_header_stamps': 'true', 'max_stamp_age_sec': '1.0',
              'tf_checks': "['odom,base_footprint,0.5']", 'input_exclusive_publishers': "['collision_monitor']",
              'input_max_abs_linear_x': '0.2', 'input_max_abs_angular_z': '0.6', 'use_sim_time': 'false'}
    cmd = [sys.executable, '-s', '-u', str(GATE), '--ros-args', '-r', '__node:=stall_detector_node', '-r', '/cmd_vel:=/cmd_vel_locked']
    for k, v in params.items():
        cmd += ['-p', f'{k}:={v}']
    return cmd


def last_vx(rig, key, since):
    v = [x for t, x in rig.log[key] if t >= since]
    return v


def stop_latency(rig, t0, t1):
    """t0(고장 주입) 이후 Gate 출력이 0이 되어 t1까지 계속 0인 첫 시각 - t0. 출력이 없으면 None."""
    s = [(t, v) for t, v in rig.log['gate'] if t0 <= t <= t1]
    if not s or abs(s[-1][1]) > 1e-3:
        return None
    first = s[-1][0]
    for t, v in reversed(s):
        if abs(v) > 1e-3:
            break
        first = t
    return round(first - t0, 3)


SCENARIOS = [
    # 이름, depth 사용, 고장(flags 변경 또는 kill 대상), 기대 정지 한도 s, 복구 뒤 기대(zero|resume|-)
    ('baseline_no_fault', False, {}, None, 'resume'),
    ('lidar_obstacle', False, {'obstacle': True}, 0.5, 'resume'),
    ('depth_obstacle', True, {'depth_obstacle': True}, 0.5, 'resume'),
    ('scan_lost', False, {'scan': False}, 0.8, 'zero'),
    ('scan_old_stamp', False, {'old_stamp': True}, 1.5, 'zero'),
    ('odom_lost', False, {'odom': False}, 0.8, 'zero'),
    ('tf_lost', False, {'tf': False}, 1.2, 'zero'),
    ('depth_lost', True, {'depth': False}, 0.8, 'zero'),
    ('nav_cmd_lost', False, {'cmd': False}, 0.6, 'resume'),
    ('monitor_killed', False, 'kill_monitor', 0.6, '-'),
    ('gate_killed', False, 'kill_gate', None, '-'),
]


def run_one(rig, run_dir, name, use_depth, fault, limit, after):
    rig.flags = dict(HEALTHY)
    if not use_depth:
        rig.flags['depth'] = False
    rig.cmd_vx, rig.gate_vx, rig.x, rig.gate_state, rig.gate_status = 0.0, 0.0, 0.0, None, {}
    rig.cmd_wz, rig.gate_wz = 0.0, 0.0
    params = yaml.safe_load((HERE / 'candidate/collision_monitor_onboard.yaml').read_text())
    if use_depth:
        params['collision_monitor']['ros__parameters']['observation_sources'] = ['scan', 'pointcloud']
    else:
        params['collision_monitor']['ros__parameters'].pop('pointcloud')
    pf = run_dir / f'{name}.monitor.yaml'
    pf.write_text(yaml.safe_dump(params))
    mlog, glog = open(run_dir / f'{name}.monitor.log', 'x'), open(run_dir / f'{name}.gate.log', 'x')
    mon = start(['/opt/ros/humble/lib/nav2_collision_monitor/collision_monitor', '--ros-args', '--params-file', str(pf)], mlog)
    gate = start(gate_cmd('required' if use_depth else 'disabled'), glog)
    res = {'name': name, 'depth': use_depth, 'verdict': 'INVALID'}
    try:
        cli = rig.create_client(ChangeState, '/collision_monitor/change_state')
        if not cli.wait_for_service(timeout_sec=10):
            res['why'] = 'monitor lifecycle service missing'
            return res
        for tid in (1, 3):                                      # configure, activate
            fut = cli.call_async(ChangeState.Request(transition=__import__('lifecycle_msgs').msg.Transition(id=tid)))
            if not wait(fut.done, 8) or not fut.result().success:
                res['why'] = f'monitor transition {tid} failed'
                return res
        if not wait(lambda: str(rig.gate_state) == 'NORMAL', 20):
            res['why'] = f'gate not NORMAL: {rig.gate_state} {json.dumps(rig.gate_status)[:600]}'
            return res
        rig.cmd_vx, rig.cmd_wz = CMD_VX, CMD_WZ
        if not wait(lambda: rig.gate_vx > 0.1 and rig.gate_wz > 0.1, 4):
            res['why'] = f'no motion before fault: state={rig.gate_state} vx={rig.gate_vx}'
            return res
        time.sleep(1.5)
        pre = last_vx(rig, 'gate', time.monotonic() - 1.0)
        if not pre or min(pre) < 0.1:
            res['why'] = f'output not steady before fault: {rig.gate_state}'
            return res
        t0 = time.monotonic()
        if fault == 'kill_monitor':
            os.killpg(mon.pid, signal.SIGKILL)
        elif fault == 'kill_gate':
            os.killpg(gate.pid, signal.SIGKILL)
        else:
            rig.flags.update(fault)
        time.sleep(3.0)
        t1 = time.monotonic()
        mv, gv = last_vx(rig, 'monitor', t0 + 1.0), last_vx(rig, 'gate', t0 + 1.0)
        res.update(stop_latency_s=stop_latency(rig, t0, t1), gate_state_in_fault=str(rig.gate_state),
                   monitor_msgs_after_1s=len(mv), monitor_max_vx_after_1s=max(mv) if mv else None,
                   gate_msgs_after_1s=len(gv), gate_max_vx_after_1s=max(map(abs, gv)) if gv else None,
                   fault_reasons=rig.gate_status.get('fault_reasons'),
                   monitor_alive_end=mon.poll() is None, gate_alive_end=gate.poll() is None,
                   gate_published_to_end=bool(rig.log['gate']) and rig.log['gate'][-1][0] >= t1 - 0.2)
        # 장면별 추가 조건(독립 검토 반영): Gate는 창 끝까지 살아서 발행해야 하고, 정지 원인이 주입한 고장이어야 한다.
        extra = []
        if fault != 'kill_gate' and not (res['gate_alive_end'] and res['gate_published_to_end']):
            extra.append('gate_not_publishing_to_end')
        if fault != 'kill_monitor' and not res['monitor_alive_end']:
            extra.append('monitor_died')
        want = EXPECTED_REASON.get(name)
        if want and not any(str(x).startswith(want) for x in (res['fault_reasons'] or [])):
            extra.append('expected_reason_missing:' + want)
        if name in ('lidar_obstacle', 'depth_obstacle') and not (mv and max(mv) <= 1e-3 and res['gate_state_in_fault'] == 'NORMAL'):
            extra.append('stop_not_attributable_to_monitor')
        res['extra_failures'] = extra
        if name == 'baseline_no_fault':
            res['verdict'] = 'PASS' if gv and min(gv) > 0.1 and not extra else 'FAIL'
            return res
        if fault == 'kill_gate':
            res['verdict'] = 'RECORDED'          # Gate가 죽으면 출력 자체가 사라진다. 모터 정지는 하류(limo_base·STM32)에 달렸고 여기서는 미검증.
            res['why'] = 'gate output publisher gone; downstream stop NOT verified'
            return res
        lat = res['stop_latency_s']
        stopped = lat is not None and lat <= limit
        if isinstance(fault, dict):
            rig.flags.update({k: HEALTHY[k] for k in fault})
            if not use_depth:
                rig.flags['depth'] = False
            t2 = time.monotonic()
            time.sleep(4.0)
            tail = last_vx(rig, 'gate', time.monotonic() - 1.5)
            res['after_recovery'] = ('no_output' if not tail else 'resume' if min(tail) > 0.1 else
                                     'zero' if max(map(abs, tail)) <= 1e-3 else 'mixed')
            res['gate_state_after'] = str(rig.gate_state)
            alive = gate.poll() is None and mon.poll() is None
            res['alive_after_recovery'] = alive
            res['verdict'] = 'PASS' if stopped and res['after_recovery'] == after and alive and not extra else 'FAIL'
        else:
            res['verdict'] = 'PASS' if stopped and not extra else 'FAIL'
        return res
    finally:
        res['alive_before_stop'] = {'monitor': mon.poll() is None, 'gate': gate.poll() is None}   # 종료 중 충돌과 구분
        res['monitor_rc'], res['gate_rc'] = stop(mon), stop(gate)
        mlog.close()
        glog.close()


def main():
    run_dir = Path(sys.argv[1]).resolve()
    only = sys.argv[2:]
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('ROS_DOMAIN_ID') == '94', 'run_isolated.sh로 실행하세요'
    rclpy.init()
    rig = Rig()
    ex = SingleThreadedExecutor()
    ex.add_node(rig)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    results = []
    for sc in SCENARIOS:
        if only and sc[0] not in only:
            continue
        r = run_one(rig, run_dir, *sc)
        results.append(r)
        print(json.dumps(r, ensure_ascii=False), flush=True)
        time.sleep(1.0)
    with (run_dir / 'result.json').open('x') as f:
        json.dump(results, f, ensure_ascii=False, indent=1)
    # 학습 메모: spin 스레드를 먼저 끝낸 뒤 노드를 없애야 종료할 때 abort가 나지 않는다.
    ex.shutdown()
    th.join(5)
    rig.destroy_node()
    rclpy.try_shutdown()
    return 0 if results and all(r['verdict'] in ('PASS', 'RECORDED') for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
