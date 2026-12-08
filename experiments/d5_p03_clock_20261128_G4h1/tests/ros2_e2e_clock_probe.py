#!/usr/bin/env python3
"""격리 ROS 2(rmw_fastrtps_cpp, lo-only netns) 실시간 토픽 통합 및 장애 지연 측정 시험.

최종 감사 추가:
  - ephemeral secrets.token_bytes(32) 런타임 생성(하드코딩 키 없음, 키/HMAC 로그 출력 없음)
  - 장애 주입 시각부터 최종 Mock 바퀴(/p03/cmd_vel_locked) 0.0 도달까지 지연 [ms] 실측
  - Phase 5: SyncMonitor가 종료/hang으로 아무 알림 없이 멈추더라도 소비 측 IndependentSyncWatchdog가
             독립 타이머로 SYNC_MONITOR_EXPIRED를 검출하고 Mock 바퀴 0 차단 확인.
"""
import json
import secrets
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'clock_sync'))

from safety_bridge import ClockSafetyBridge  # noqa: E402
from sync_monitor import SyncConfig, SyncMonitor, sign_clock_health  # noqa: E402


def make_csv(ref_id='64637B7E', ref_ip='127.0.0.1', stratum=3, ref_time=1795850000.0,
             sys_time=0.0, root_delay=0.001, root_disp=0.0003, leap='Normal') -> str:
    return (f'{ref_id},{ref_ip},{stratum},{ref_time:.6f},{sys_time:.9f},+0.000000000,'
            f'0.000050000,0.000,+0.000,0.100,{root_delay:.9f},{root_disp:.9f},8.0,{leap}')


class EdgeSimNode(Node):
    def __init__(self, key: bytes, bad_key: bytes):
        super().__init__('p03_edge_sim')
        self.key = key
        self.bad_key = bad_key
        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.health_pub = self.create_publisher(String, '/p03/edge/clock_health', rel)
        self.probe_resp_pub = self.create_publisher(String, '/p03/clock_probe_resp', rel)
        self.scan_pub = self.create_publisher(LaserScan, '/p03/edge/scan', be)
        self.create_subscription(String, '/p03/clock_probe_req', self.on_probe_req, rel)
        self.create_subscription(Twist, '/p03/cmd_vel_locked', self.on_wheel_cmd, rel)

        self.seq = 0
        self.boot_id = 'edge-boot-201'
        self.session_id = 'edge-sess-1'
        self.wall_bias_ns = 0
        self.publish_enabled = True
        self.send_forged = False
        self.wheel_msgs = []
        self.scan_stamps_sent = []

    def now_edge_wall_ns(self) -> int:
        return time.time_ns() + self.wall_bias_ns

    def publish_health_and_scan(self):
        if not self.publish_enabled:
            return
        self.seq += 1
        w = self.now_edge_wall_ns()
        m = time.monotonic_ns()
        b = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        key = self.bad_key if self.send_forged else self.key
        msg = sign_clock_health({
            'role': 'edge',
            'robot_id': 'limo-01',
            'sender_id': 'edge_clock',
            'boot_id': self.boot_id,
            'session_id': self.session_id,
            'seq': self.seq,
            'wall_ns': w,
            'mono_ns': m,
            'boottime_ns': b,
            'chrony_csv': make_csv(ref_id='7F7F0101', ref_ip='', stratum=10, ref_time=w / 1e9 - 1.0),
        }, key)
        self.health_pub.publish(String(data=json.dumps(msg)))

        scan = LaserScan()
        scan.header.frame_id = 'laser_link'
        scan.header.stamp.sec = int(w // 1_000_000_000)
        scan.header.stamp.nanosec = int(w % 1_000_000_000)
        scan.angle_min = -1.57
        scan.angle_max = 1.57
        scan.angle_increment = 0.5
        scan.ranges = [1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6]
        self.scan_stamps_sent.append(w)
        self.scan_pub.publish(scan)

    def on_probe_req(self, m: String):
        if not self.publish_enabled:
            return
        d = json.loads(m.data)
        t2_w = self.now_edge_wall_ns()
        t2_m = time.monotonic_ns()
        t3_w = self.now_edge_wall_ns()
        t3_m = time.monotonic_ns()
        rep = sign_clock_health({
            'robot_id': d['robot_id'],
            'central_session_id': d['central_session_id'],
            'seq': d['seq'],
            'probe_nonce': d['probe_nonce'],
            'boot_id': self.boot_id,
            't2_e_wall_ns': t2_w,
            't2_e_mono_ns': t2_m,
            't3_e_wall_ns': t3_w,
            't3_e_mono_ns': t3_m,
        }, self.key)
        self.probe_resp_pub.publish(String(data=json.dumps(rep)))

    def on_wheel_cmd(self, m: Twist):
        self.wheel_msgs.append((time.monotonic(), float(m.linear.x), float(m.angular.z)))


class CentralGuardNode(Node):
    def __init__(self, key: bytes):
        super().__init__('p03_central_guard')
        self.key = key
        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.mon = SyncMonitor(SyncConfig(robot_id='limo-01', central_session_id='cs-ros2-1',
                                          max_health_age_s=0.6), key)
        self.bridge = ClockSafetyBridge(self.mon, max_monitor_age_s=0.6)

        self.probe_req_pub = self.create_publisher(String, '/p03/clock_probe_req', rel)
        self.wheel_pub = self.create_publisher(Twist, '/p03/cmd_vel_locked', rel)
        self.create_subscription(String, '/p03/edge/clock_health', self.on_edge_health, rel)
        self.create_subscription(String, '/p03/clock_probe_resp', self.on_probe_resp, rel)
        self.create_subscription(LaserScan, '/p03/edge/scan', self.on_scan, be)

        self.c_seq = 0
        self.monitor_alive = True
        self.last_decision = None
        self.last_consumer_status = (False, 'INIT')
        self.accepted_scans = []
        self.rejected_scans = []
        self.health_events = []

    def step_central(self):
        m = time.monotonic_ns()
        w = time.time_ns()
        if self.monitor_alive:
            self.c_seq += 1
            b = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
            c_msg = sign_clock_health({
                'role': 'central',
                'robot_id': 'limo-01',
                'sender_id': 'central_net',
                'boot_id': 'central-boot-1',
                'session_id': 'central-sess-1',
                'seq': self.c_seq,
                'wall_ns': w,
                'mono_ns': m,
                'boottime_ns': b,
                'chrony_csv': make_csv(ref_id='7F7F0101', ref_ip='', stratum=10, ref_time=w / 1e9 - 1.0),
            }, self.key)
            self.mon.update_central(c_msg, m)
            req = self.mon.issue_probe(m, w)
            self.probe_req_pub.publish(String(data=json.dumps(req)))
            dec = self.bridge.step(m / 1e9, w, edge_boot_id=201,
                                   edge_state=3 if self.bridge.binder.state == 'ACTIVE' else 2)
            self.last_decision = dec
            self.last_consumer_status = (dec.ok, dec.reason)
        else:
            # SyncMonitor 프로세스가 무음 hang/종료된 상황: 소비 측 독립 감시기만 실행
            ok, reason = self.bridge.tick_consumer(m / 1e9, w, edge_boot_id=201,
                                                   edge_state=3 if self.bridge.binder.state == 'ACTIVE' else 2)
            self.last_consumer_status = (ok, reason)

        tw = Twist()
        tw.linear.x = float(self.bridge.wheel_cmd[0])
        tw.angular.z = float(self.bridge.wheel_cmd[1])
        self.wheel_pub.publish(tw)

    def on_edge_health(self, m: String):
        if not self.monitor_alive:
            return
        d = json.loads(m.data)
        why = self.mon.update_edge_health(d, time.monotonic_ns())
        if why is not None:
            self.health_events.append(why)

    def on_probe_resp(self, m: String):
        if not self.monitor_alive:
            return
        d = json.loads(m.data)
        self.mon.on_probe_reply(d, time.monotonic_ns(), time.time_ns())

    def on_scan(self, m: LaserScan):
        rx_mono = time.monotonic_ns()
        stamp_ns = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        res = self.bridge.evaluate_sensor_sample('scan', stamp_ns, rx_mono, rx_mono, time.time_ns(), 250_000_000)
        if res['ok']:
            self.accepted_scans.append(res)
        else:
            self.rejected_scans.append(res)


def spin_for(exec_, secs: float, step_fn=None, edge=None):
    end = time.monotonic() + secs
    next_tick = time.monotonic()
    while time.monotonic() < end:
        exec_.spin_once(timeout_sec=0.01)
        now = time.monotonic()
        if now >= next_tick:
            next_tick = now + 0.05
            if edge is not None:
                edge.publish_health_and_scan()
            if step_fn is not None:
                step_fn()


def first_zero_after(wheel_msgs, t_fault):
    for t, vx, wz in wheel_msgs:
        if t >= t_fault and abs(vx) < 1e-6 and abs(wz) < 1e-6:
            return (t - t_fault) * 1000.0
    return None


def main():
    out_dir = Path(sys.argv[1])
    key = secrets.token_bytes(32)
    bad_key = secrets.token_bytes(32)
    rclpy.init()
    edge = EdgeSimNode(key, bad_key)
    central = CentralGuardNode(key)
    ex = SingleThreadedExecutor()
    ex.add_node(edge)
    ex.add_node(central)

    results = []

    def check(name: str, ok: bool, detail: str):
        results.append({'name': name, 'status': 'PASS' if ok else 'FAIL', 'detail': detail})
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}", flush=True)

    try:
        def hb_tick(state_code=2, approved=False, auth_active=False):
            t_m = time.monotonic()
            central.bridge.binder.on_heartbeat(t_m, token=100 + edge.seq, generation=1, session_id=1,
                                               state=state_code, reason='OK', boot_id=201, fault_epoch=1,
                                               approved=approved, approval_epoch=1 if approved else 0)
            if auth_active:
                central.bridge.binder.on_authority(t_m, True, 'ros2-auth-1', 201, 1)
                central.bridge.binder.on_twist(t_m, 0.12, 0.0)
            central.step_central()

        central.bridge.binder.state = 'STANDBY'
        central.bridge.binder.session_id = 1
        central.bridge.binder.generation = 1
        central.bridge.binder.boot_id = 201
        central.bridge.binder.open_fault_epoch = 1
        spin_for(ex, 1.5, step_fn=lambda: hb_tick(2, False, False), edge=edge)

        t_now = time.monotonic()
        central.bridge.gate.arm_request('ros2-op', 'central-p03', t_now)
        central.bridge.binder.on_authority(t_now, True, 'ros2-auth-1', 201, 1)
        central.step_central()
        central.bridge.binder.on_approve_result(time.monotonic(), True, 'OK', 'ros2-auth-1')
        spin_for(ex, 0.4, step_fn=lambda: hb_tick(3, True, True), edge=edge)

        nonzero_phase1 = [w for w in edge.wheel_msgs if abs(w[1]) > 1e-4]
        stamp_preserved = (len(central.accepted_scans) > 0 and central.accepted_scans[-1]['original_stamp_ns'] in edge.scan_stamps_sent)
        check('phase1_normal_sync_drive_and_stamp_preserved',
              bool(nonzero_phase1) and stamp_preserved and central.last_decision.ok,
              f'nonzero_cmds={len(nonzero_phase1)} accepted_scans={len(central.accepted_scans)} dec={central.last_decision.reason}')

        # Phase 2: 위조 ClockHealth + Edge +30ms 점프 주입 및 차단 지연 실측
        edge.send_forged = True
        spin_for(ex, 0.2, step_fn=central.step_central, edge=edge)
        edge.send_forged = False
        t_fault_jump = time.monotonic()
        edge.wall_bias_ns = 30_000_000
        spin_for(ex, 0.35, step_fn=central.step_central, edge=edge)

        jump_cutoff_ms = first_zero_after(edge.wheel_msgs, t_fault_jump)
        last_wheel = edge.wheel_msgs[-1]
        check('phase2_forged_and_jump_fail_closed_wheel_zero',
              (not central.last_decision.ok) and abs(last_wheel[1]) < 1e-6 and jump_cutoff_ms is not None
              and central.bridge.gate.arm is None and ('EDGE_HEALTH_AUTH_FAILED' in central.health_events),
              f'dec={central.last_decision.reason} cutoff_ms={jump_cutoff_ms:.2f} arm={central.bridge.gate.arm}')

        # Phase 3: 시계 복구 후에도 자동 재개 금지 검증
        edge.wall_bias_ns = 0
        wheel_idx_before_rec = len(edge.wheel_msgs)
        spin_for(ex, 0.4, step_fn=central.step_central, edge=edge)
        nonzero_rec = [w for w in edge.wheel_msgs[wheel_idx_before_rec:] if abs(w[1]) > 1e-4 or abs(w[2]) > 1e-4]
        check('phase3_no_auto_resume_after_recovery',
              len(nonzero_rec) == 0 and central.bridge.gate.arm is None and central.bridge.fence.block is not None,
              f'nonzero_rec={len(nonzero_rec)} fence_block={central.bridge.fence.block}')

        # Phase 4: Edge ClockHealth 중단 → EDGE_HEALTH_EXPIRED
        central.mon.reset_generation()
        central.bridge.watchdog.reset()
        spin_for(ex, 0.25, step_fn=central.step_central, edge=edge)
        edge.publish_enabled = False
        spin_for(ex, 0.85, step_fn=central.step_central, edge=edge)
        check('phase4_edge_health_process_death_expired',
              (not central.last_decision.ok) and central.last_decision.reason in ('EDGE_HEALTH_EXPIRED', 'CLOCK_PROBE_EXPIRED'),
              f'dec={central.last_decision.reason}')

        # Phase 5: SyncMonitor 자체 무음 hang 시 소비 측 IndependentSyncWatchdog 만료 검출 및 정지 지연 실측
        edge.publish_enabled = True
        central.mon.reset_generation()
        central.bridge.watchdog.reset()
        central.bridge.fence = type(central.bridge.fence)()
        central.bridge.guard = type(central.bridge.guard)(central.bridge.guard.cfg)
        spin_for(ex, 1.5, step_fn=lambda: hb_tick(2, False, False), edge=edge)
        t_now2 = time.monotonic()
        central.bridge.gate.arm_request('ros2-op', 'central-p03', t_now2)
        central.bridge.binder.on_authority(t_now2, True, 'ros2-auth-2', 201, 1)
        central.step_central()
        central.bridge.binder.on_approve_result(time.monotonic(), True, 'OK', 'ros2-auth-2')
        spin_for(ex, 0.25, step_fn=lambda: hb_tick(3, True, True), edge=edge)

        t_hang = time.monotonic()
        central.monitor_alive = False  # SyncMonitor 무음 정지(어떠한 종료 알림도 발행 안 함)
        spin_for(ex, 0.85, step_fn=central.step_central, edge=edge)
        hang_cutoff_ms = first_zero_after(edge.wheel_msgs, t_hang)
        check('phase5_silent_sync_monitor_hang_independent_expiry',
              (not central.last_consumer_status[0]) and central.last_consumer_status[1] == 'SYNC_MONITOR_EXPIRED'
              and hang_cutoff_ms is not None and abs(edge.wheel_msgs[-1][1]) < 1e-6,
              f'consumer={central.last_consumer_status} cutoff_ms={hang_cutoff_ms:.2f} arm={central.bridge.gate.arm}')

        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / 'ros2_result.json').write_text(json.dumps({'results': results}, indent=2))
        sys.exit(1 if any(r['status'] != 'PASS' for r in results) else 0)
    finally:
        ex.shutdown()
        edge.destroy_node()
        central.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
