#!/usr/bin/env python3
"""스캔과 Gate 증거 교환을 로컬 DDS에서 검증한다. Gate 출력은 메모리의 숫자다."""

import argparse
from collections import Counter
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import time

from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from c1_guard.node import LATEST, SENSOR, STATIC
from c1_guard.protocol import MS, evidence_usable
from limo_c1_experiment.msg import C1Evidence, C1Request
from test_core import ARC, BACK, FRONT, LASER, STEP, TURN


def ns():
    return time.monotonic_ns()


def shift_stamp(node, seconds=0.0):
    seconds_ns = node.get_clock().now().nanoseconds + round(seconds * 1e9)
    stamp = node.get_clock().now().to_msg()
    stamp.sec, stamp.nanosec = divmod(seconds_ns, 1_000_000_000)
    return stamp


def make_scan(node, point=None, shift=-0.08, mode="full", frame="laser_link"):
    scan = LaserScan()
    scan.header.frame_id, scan.header.stamp = frame, shift_stamp(node, shift)
    scan.angle_min, scan.angle_increment = -math.pi, STEP
    scan.angle_max = -math.pi + STEP * 719
    scan.range_min, scan.range_max = 0.01, 10.0
    scan.scan_time, scan.time_increment = 0.1, 0.0001
    values = [4.0] * 720
    if point is not None:
        x, y = point[0] - LASER[0], point[1]
        values[round((math.atan2(y, x) + math.pi) / STEP) % len(values)] = math.hypot(x, y)
    if mode == "empty":
        values = []
    elif mode == "invalid":
        values = [math.inf, math.nan, -1.0, 0.0, 10.0] * 144
    elif mode == "partial":
        values[540] = math.nan
    elif mode == "outside_fov":
        scan.angle_min = -1.919862
        values = values[:441]
        scan.angle_max = scan.angle_min + STEP * (len(values) - 1)
    scan.ranges = values
    return scan


def tf(parent, child, x=0.0, w=1.0):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = parent, child
    msg.transform.translation.x = x
    msg.transform.rotation.w = w
    return msg


@dataclass
class GateModel:
    # 요청과 속도 출력에 필요한 최소 상태. 실제 E1·Lease와 연결하지 않는다.
    boot: int
    epoch: int = 1
    guard: int = 0
    last_answer: int = 0
    approved: bool = False
    upstream_ok: bool = True
    hold: bool = False

    def output(self, evidence, request, command_epoch, now):
        if not self.approved or not self.upstream_ok or self.hold or command_epoch != self.epoch:
            return 0.0
        state = dict(gate_boot=self.boot, epoch=self.epoch, guard_boot=self.guard, now=now, v=0.15, w=0.0)
        if (request is None or request.request_id < self.last_answer
                or not evidence_usable(evidence, request, **state)):
            self.hold = True
            return 0.0
        self.last_answer = request.request_id
        return 0.15

    def approve_new(self, epoch):
        assert epoch > self.epoch
        self.epoch, self.approved, self.hold = epoch, True, False


class Bus(Node):
    def __init__(self, namespace):
        super().__init__("test_bus", namespace=namespace)
        self.scan = self.create_publisher(LaserScan, "scan", SENSOR)
        self.odom = self.create_publisher(Odometry, "odom", SENSOR)
        self.static = self.create_publisher(TFMessage, "tf_static", STATIC)
        self.request = self.create_publisher(C1Request, "request", LATEST)
        self.answers = {}
        self.measurements = []
        self.counts = Counter()
        self.create_subscription(C1Evidence, "evidence", self.record, LATEST)
        self.boot = secrets.randbits(64) or 1
        self.seq = 0

    def record(self, ans):
        self.answers[ans.request_id] = ans
        self.counts[ans.reason] += 1
        self.measurements.append((ans.processing_ns / MS, (ns() - ans.request_steady_ns) / MS))

    def pump(self, seconds, spin_step=0.003):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=spin_step)

    def write_odom(self, vx=0.0, wz=0.0):
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = "odom", "base_link"
        msg.header.stamp = shift_stamp(self)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = vx, wz
        self.odom.publish(msg)

    def issue(self, window=FRONT, epoch=1):
        self.seq += 1
        req = C1Request(gate_boot=self.boot, motion_epoch=epoch, request_id=self.seq, issued_steady_ns=ns(),
                        min_linear=window.low_v, max_linear=window.high_v,
                        min_angular=window.low_w, max_angular=window.high_w)
        self.request.publish(req)
        return req

    def pair(self, window=FRONT, epoch=1, timeout=0.4):
        req = self.issue(window, epoch)
        end = time.monotonic() + timeout
        while req.request_id not in self.answers and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.004)
        answer = self.answers.pop(req.request_id, None)
        if answer is None:
            raise TimeoutError("C1 result timed out")
        return req, answer

    def send(self, **scan):
        self.scan.publish(make_scan(self, **scan))
        self.write_odom()
        self.pump(0.012)


def assert_reason(bus, name, expected, window=FRONT, **scan):
    bus.send(**scan)
    req, answer = bus.pair(window)
    assert answer.reason == expected, (name, answer.reason, expected)
    print(f"PASS {name} {answer.reason}", flush=True)
    return req, answer


def c1_validation(bus, proc, duration):
    bus.pump(0.5)
    assert bus.request.get_subscription_count() == 1
    published = bus.get_publisher_names_and_types_by_node("c1_collision_guard", "/c1_trial")
    assert ("/c1_trial/evidence", ["limo_c1_experiment/msg/C1Evidence"]) in published
    assert not any("geometry_msgs/msg/Twist" in types or "/cmd_vel" in name for name, types in published)
    print("PASS C1 발행 그래프에 속도 명령 없음", flush=True)
    assert bus.pair()[1].reason == "SCAN_MISSING_OR_STALE"
    bus.scan.publish(make_scan(bus))
    bus.pump(0.012)
    assert bus.pair()[1].reason == "ODOM_MISSING_OR_STALE"
    print("PASS 기동 시 scan·odom 부재 차단", flush=True)
    assert_reason(bus, "기동 및 TF 누락", "TF_INVALID")
    bus.static.publish(TFMessage(transforms=[tf("base_footprint", "base_link"),
                                             tf("base_link", "laser_link", x=LASER[0])]))
    bus.pump(0.03)
    req, ans = assert_reason(bus, "Central 없는 로컬 정상 경로", "CLEAR")
    gate = GateModel(bus.boot, guard=ans.guard_boot, approved=True)
    assert gate.output(ans, req, 1, ns()) == 0.15
    fault_start = ns()
    req, ans = assert_reason(bus, "전방 장애물", "OBSTACLE", point=(0.33, 0.0))
    assert gate.output(ans, req, 1, ns()) == 0
    print(f"METRIC obstacle_to_memory_zero_ms {(ns() - fault_start) / MS:.3f}", flush=True)
    req, ans = assert_reason(bus, "장애물 제거", "CLEAR")
    assert gate.output(ans, req, 1, ns()) == 0
    assert GateModel(secrets.randbits(64) or 1, guard=ans.guard_boot).output(ans, req, 1, ns()) == 0
    assert GateModel(secrets.randbits(64) or 1, guard=ans.guard_boot, approved=True).output(ans, req, 1, ns()) == 0
    gate.approve_new(2)
    assert gate.output(ans, req, 1, ns()) == 0
    bus.send()
    req, ans = bus.pair(epoch=2)
    assert gate.output(ans, req, 2, ns()) == 0.15
    gate.upstream_ok = False
    assert gate.output(ans, req, 2, ns()) == 0
    print("PASS Gate 모형의 재시작·이전 세대·승인 래치·상위 차단 우선", flush=True)

    assert_reason(bus, "후방 장애물", "OBSTACLE", BACK, point=(-0.33, 0.0))
    assert_reason(bus, "측면·회전 모서리", "OBSTACLE", TURN, point=(0.18, 0.255))
    assert_reason(bus, "곡선 주행", "OBSTACLE", ARC, point=(0.28, 0.27))
    assert_reason(bus, "후방 시야 밖", "COVERAGE_UNKNOWN", mode="outside_fov")
    assert_reason(bus, "일부 빔만 무효", "COVERAGE_UNKNOWN", mode="partial")
    assert_reason(bus, "비정상 거리", "SCAN_INVALID", mode="invalid")
    assert_reason(bus, "빈 LaserScan", "SCAN_MISSING_OR_STALE", mode="empty")
    assert_reason(bus, "지연 스캔", "SCAN_MISSING_OR_STALE", shift=-0.50)
    assert_reason(bus, "미래 타임스탬프", "SCAN_MISSING_OR_STALE", shift=0.50)
    assert_reason(bus, "입력 프레임 불일치", "SCAN_MISSING_OR_STALE", frame="foreign_sensor")
    assert_reason(bus, "센서 복구", "CLEAR")
    bus.pump(0.30)
    bus.write_odom()
    assert bus.pair()[1].reason == "SCAN_MISSING_OR_STALE"
    print("PASS LiDAR 무수신 후 만료", flush=True)

    malformed_flood(bus)
    profile(bus, proc, duration)

    for fault in (signal.SIGSTOP, signal.SIGKILL):
        # 두 장애의 양성 대조와 만료를 각각 새 프로세스로 확인한다.
        proc.stop()
        proc.start()
        bus.pump(0.5)
        req, ans = assert_reason(bus, "Guard 장애 시험 양성 대조", "CLEAR")
        gate = GateModel(bus.boot, guard=ans.guard_boot, approved=True)
        assert gate.output(ans, req, 1, ns()) == 0.15
        start = ns()
        proc.child.send_signal(fault)
        while gate.output(ans, req, 1, ns()) != 0.0:
            assert ns() - start < 200 * MS
            time.sleep(0.002)
        print(f"PASS {fault.name} zero_ms={(ns() - start) / MS:.3f}", flush=True)
        if fault == signal.SIGSTOP:
            proc.child.send_signal(signal.SIGCONT)

    gate = GateModel(bus.boot, guard=ans.guard_boot, approved=True)
    proc.stop()
    restart_at = ns()
    proc.start()
    # SIGKILL 뒤 DDS 재탐색 중 초기에 보낸 요청은 늦은 구독자에게 재전달되지 않는다.
    # VOLATILE 계약을 지키며, 소비자가 하는 것처럼 새 ID로 재시도하고 그 사이 출력은 0이다.
    while ns() - restart_at < 6_000 * MS:
        bus.send()
        try:
            req, restarted = bus.pair(timeout=0.16)
        except TimeoutError:
            continue
        if restarted.reason == "CLEAR" and restarted.guard_boot != ans.guard_boot:
            break
    else:
        raise AssertionError("재시작한 Guard를 6초 안에 발견하지 못함")
    assert gate.output(restarted, req, 1, ns()) == 0.0
    print(f"PASS 새 Guard 부팅은 이전 Gate 승인 차단 rediscovery_ms={(ns() - restart_at) / MS:.3f}",
          flush=True)

    # 잘못된 TF는 transient-local 이력에 남으므로 모든 재시작 검증 이후 발행한다.
    bus.static.publish(TFMessage(transforms=[tf("base_link", "laser_link", x=LASER[0], w=0.0)]))
    bus.pump(0.03)
    assert_reason(bus, "잘못된 고정 TF", "TF_INVALID")


def malformed_flood(bus):
    for _ in range(4):
        for _ in range(15):
            msg = make_scan(bus, mode="invalid")
            msg.ranges = [math.nan] * 4096
            bus.scan.publish(msg)
        bus.write_odom()
        bus.pump(0.035)
        assert bus.pair()[1].reason == "SCAN_MISSING_OR_STALE"
    print("PASS 과대·무효 스캔 폭주 중 CLEAR 없음", flush=True)


def profile(bus, proc, duration):
    rss = []
    t0 = time.monotonic()
    initial_cpu = proc.cpu()
    next_scan = next_odom = next_req = next_sample = t0
    bus.measurements.clear()
    bus.answers.clear()
    bus.counts.clear()
    burst_n = 0
    request_n = 0
    while time.monotonic() - t0 < duration:
        now = time.monotonic()
        burst = 3.0 <= now - t0 < 5.0
        if now >= next_scan or burst:
            msg = make_scan(bus)
            if burst:
                burst_n += 1
                if burst_n % 25 == 0:
                    msg.ranges = [math.nan] * 4096
            bus.scan.publish(msg)
            next_scan = now + 0.1
        if now >= next_odom:
            bus.write_odom()
            next_odom = now + 0.02
        if now >= next_req:
            bus.issue()
            request_n += 1
            next_req = now + (0.006 if burst else 0.04)
        if now >= next_sample:
            rss.append(proc.rss())
            next_sample += 2.0
        rclpy.spin_once(bus, timeout_sec=0.001 if burst else 0.002)
        bus.answers.clear()
    max_cpu_seconds = proc.cpu() - initial_cpu
    elapsed = time.monotonic() - t0
    proc_ms, rtt_ms = np.asarray(bus.measurements).T
    assert bus.counts["CLEAR"] > 0 and max(proc_ms) < 65.0, bus.counts
    assert not (set(bus.counts) - {"CLEAR", "SCAN_MISSING_OR_STALE", "ODOM_MISSING_OR_STALE",
                                   "EVIDENCE_EXPIRED"}), bus.counts
    print("METRIC profile " + json.dumps(dict(
        duration_s=round(elapsed, 2), requests=request_n, results=dict(bus.counts), flood_scans=burst_n,
        cpu_percent=round(100 * max_cpu_seconds / elapsed, 2), rss_kib_min=min(rss), rss_kib_max=max(rss),
        compute_ms_p50=round(np.percentile(proc_ms, 50), 3), compute_ms_p95=round(np.percentile(proc_ms, 95), 3),
        compute_ms_max=round(max(proc_ms), 3), dds_roundtrip_ms_p95=round(np.percentile(rtt_ms, 95), 3),
    )), flush=True)


class Process:
    def __init__(self, command, path):
        self.command, self.path, self.child = command, path, None

    def start(self):
        with self.path.open("a", encoding="utf-8") as log:
            self.child = subprocess.Popen(self.command, stdout=log, stderr=subprocess.STDOUT)

    def stop(self):
        if self.child is not None and self.child.poll() is None:
            self.child.terminate()
            try:
                self.child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait(timeout=3)

    def rss(self):
        rows = Path(f"/proc/{self.child.pid}/status").read_text().splitlines()
        return int(next(row.split()[1] for row in rows if row.startswith("VmRSS:")))

    def cpu(self):
        fields = Path(f"/proc/{self.child.pid}/stat").read_text().rsplit(")", 1)[1].split()
        return (int(fields[11]) + int(fields[12])) / os.sysconf("SC_CLK_TCK")


def nav2_validation(log_dir):
    base = Path("/opt/ros/humble/lib/nav2_collision_monitor/collision_monitor")
    params = Path(__file__).resolve().parent / "nav2_audit.yaml"
    proc = Process([str(base), "--ros-args", "-r", "__ns:=/c1_nav2_audit",
                    "--params-file", str(params)], log_dir / "nav2.log")
    node = Node("audit", namespace="/c1_nav2_audit")
    monitor = node.create_client(ChangeState, "collision_monitor/change_state")
    scan = node.create_publisher(LaserScan, "scan", SENSOR)
    cmd = node.create_publisher(Twist, "vel_in", LATEST)
    outputs = []
    node.create_subscription(Twist, "vel_out", lambda msg: outputs.append(msg.linear.x), LATEST)

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.003)

    def confirm(label, expect):
        outputs.clear()
        twist = Twist()
        twist.linear.x = 0.125
        for _ in range(3):
            cmd.publish(twist)
            pump(0.02)
        assert outputs and all(v == expect for v in outputs), (label, outputs, expect)
        print(f"PASS Nav2 1.1.20 {label} output={outputs[-1]} m/s", flush=True)

    def obstacle(frame):
        msg = make_scan(node, shift=-0.075, frame=frame)
        # Humble의 STOP 조건은 영역 안의 빔 수가 max_points보다 커야 한다.
        ranges = list(msg.ranges)
        ranges[357:364] = [0.25] * 7
        msg.ranges = ranges
        scan.publish(msg)
        pump(0.02)

    try:
        proc.start()
        assert monitor.wait_for_service(timeout_sec=6.0)
        for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            call = monitor.call_async(ChangeState.Request(transition=Transition(id=step)))
            rclpy.spin_until_future_complete(node, call, timeout_sec=5.0)
            assert call.done() and call.result().success
        pump(0.20)
        confirm("스캔 부재", 0.125)
        obstacle("base_test")
        confirm("유효한 장애물", 0.0)
        pump(0.20)
        confirm("스캔 만료", 0.125)
        obstacle("missing_tf")
        confirm("TF 누락", 0.125)
    finally:
        proc.stop()
        node.destroy_node()


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("--guard", required=True)
    cli.add_argument("--log-dir", type=Path, required=True)
    cli.add_argument("--duration", type=float, default=120.0)
    args = cli.parse_args()
    assert args.duration >= 6.0
    rclpy.init()
    bus = Bus("/c1_trial")
    proc = Process([args.guard, "--ros-args", "-r", "__ns:=/c1_trial"], args.log_dir / "guard.log")
    try:
        nav2_validation(args.log_dir)
        proc.start()
        c1_validation(bus, proc, args.duration)
    finally:
        proc.stop()
        bus.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
