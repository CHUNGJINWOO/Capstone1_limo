#!/usr/bin/env python3
"""[EKF 분석] 입력 변환(Claude-04 어댑터 core 사본 + 변형별 공분산 정책) → 실제 ekf_node → 출력 기록. 격리 netns 안, 실시간.

사용: feed.py <scenario.pkl> <변형> <새 결과.pkl>
변형: E0 후보 그대로 / E1 ICP 기각 문턱 제거 / W2·W5 바퀴 vx 분산 1e-2·5e-2 고정 / A 적응(바퀴−ICP 속력 초과) / P ICP 위치 융합
"""
import math
import pickle
import sys
import time
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

sys.path.insert(0, __file__.rsplit('/', 1)[0])
import common as C  # noqa: E402

# 적응 정책 값 — 개발 주행 기록(runs/dev_excess_r2.txt)만 보고 시험 실행 전에 고정
A_WINDOW, A_TH, A_N, A_VAR = 0.6, 0.08, 2, 1.0


class Policy:
    def __init__(self, variant):
        self.v = variant
        self.core = C.core.Adapter('full')
        self.wheel, self.icp = deque(), deque()
        self.flag, self.up, self.dn, self.prev = False, 0, 0, None
        self.flag_log = []

    def on_wheel(self, ns, now, rx, vx, vy):
        out = self.core.wheel(ns, now, rx, vx, vy)
        if not out:
            return None
        self.wheel.append((ns * 1e-9, vx))
        while self.wheel and ns * 1e-9 - self.wheel[0][0] > 2.0:
            self.wheel.popleft()
        if self.v == 'W2':
            out['var_vx'] = 1e-2
        elif self.v == 'W5':
            out['var_vx'] = 5e-2
        elif self.v == 'A' and self.flag:
            out['var_vx'] = A_VAR
        return out

    def on_icp(self, ns, now, rx, vx, vy, wz):
        out = self.core.icp(ns, now, rx, vx, vy, wz)
        if not out:
            return None
        h = ns * 1e-9
        self.icp.append((h, vx))
        while self.icp and h - self.icp[0][0] > 2.0:
            self.icp.popleft()
        if self.v == 'A':
            if self.prev is not None and h - self.prev > 0.35 or self.core.degenerate:
                self.flag, self.up, self.dn = False, 0, 0          # 퇴화(관측 불가)·공백이면 판단하지 않고 후보 기본값
            self.prev = h
            w = [s for t, s in self.wheel if h - A_WINDOW < t <= h + 0.02]
            i = [s for t, s in self.icp if h - A_WINDOW < t <= h + 1e-6]
            if not self.core.degenerate and len(w) >= 5 and len(i) >= 4:
                e = abs(float(np.mean(w))) - abs(float(np.mean(i)))
                use = abs(float(np.mean(w))) >= 0.05 and e > A_TH
                self.up, self.dn = (self.up + 1, 0) if use else (0, self.dn + 1)
                if not self.flag and self.up >= A_N:
                    self.flag = True
                elif self.flag and self.dn >= A_N:
                    self.flag = False
            self.flag_log.append((h, self.flag))
        return out


def stamp(h, ns):
    h.stamp.sec, h.stamp.nanosec = ns // 1_000_000_000, ns % 1_000_000_000


def main():
    scen = pickle.load(open(sys.argv[1], 'rb'))
    variant, out_path = sys.argv[2], sys.argv[3]
    pol = Policy(variant)
    rclpy.init()
    n = rclpy.create_node('ekf_slip_feeder')
    rel = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
    pw = n.create_publisher(Odometry, '/d5/ekf/in/wheel', rel)
    pi = n.create_publisher(Odometry, '/d5/ekf/in/icp', rel)
    pm = n.create_publisher(Imu, '/d5/ekf/in/imu', rel)
    rec = []
    n.create_subscription(Odometry, '/d5/ekf/odom', lambda m: rec.append((
        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
        2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w), m.twist.twist.linear.x)), QoSProfile(depth=100))
    end = time.time() + 20
    while time.time() < end and min(pw.get_subscription_count(), pi.get_subscription_count(), pm.get_subscription_count()) < 1:
        rclpy.spin_once(n, timeout_sec=0.1)
    assert pw.get_subscription_count() and pi.get_subscription_count() and pm.get_subscription_count(), 'ekf_node 미연결'
    for _ in range(20):
        rclpy.spin_once(n, timeout_sec=0.05)
    t0 = time.time() + 0.5
    late = []
    for pub_rel, st_rel, kind, v in scen['ev']:
        when = t0 + pub_rel
        while True:
            left = when - time.time()
            rclpy.spin_once(n, timeout_sec=max(0.0, min(left, 0.002)))
            if time.time() >= when:
                break
        late.append(time.time() - when)
        ns = int((t0 + st_rel) * 1e9)
        now, rx = n.get_clock().now().nanoseconds, time.monotonic()
        if kind == 'info':
            pol.core.scan(ns, None if not math.isfinite(v) else float(v))
        elif kind == 'wheel':
            o = pol.on_wheel(ns, now, rx, float(v[0]), float(v[1]))
            if o:
                pw.publish(odom(ns, o))
        elif kind == 'imu':
            o = pol.core.imu(ns, now, rx, float(v))
            if o:
                m = Imu()
                stamp(m.header, ns)
                m.header.frame_id, m.angular_velocity.z = 'base_footprint', float(o['wz'])
                m.angular_velocity_covariance = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, o['var_wz']]
                m.orientation_covariance[0] = m.linear_acceleration_covariance[0] = -1.0
                m.orientation.w = 1.0
                pm.publish(m)
        else:
            o = pol.on_icp(ns, now, rx, float(v[0]), float(v[1]), float(v[2]))
            if o:
                msg = odom(ns, o)
                if variant == 'P':
                    x, y, yaw = float(v[3]), float(v[4]), float(v[5])
                    along = 1.0 if pol.core.degenerate else 0.004
                    c, s = math.cos(yaw), math.sin(yaw)
                    R = np.array([[c, -s], [s, c]])
                    cov = R @ np.diag([along, 0.004]) @ R.T
                    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
                    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                    pc = [1.0e3 if i % 7 == 0 else 0.0 for i in range(36)]
                    pc[0], pc[1], pc[6], pc[7] = float(cov[0, 0]), float(cov[0, 1]), float(cov[1, 0]), float(cov[1, 1])
                    msg.pose.covariance = pc
                pi.publish(msg)
    stop = time.time() + 1.0
    while time.time() < stop:
        rclpy.spin_once(n, timeout_sec=0.05)
    pickle.dump(dict(t0=t0, rec=rec, counts=pol.core.counts, flag=pol.flag_log, late_p99=float(np.percentile(late, 99)), late_max=float(max(late))), open(out_path, 'xb'))
    print(variant, '출력', len(rec), '발행 지연 p99 %.4f 최대 %.3f s' % (np.percentile(late, 99), max(late)), {k: c for k, c in pol.core.counts.items() if not k.endswith(':OK')})
    n.destroy_node()
    rclpy.shutdown()


def odom(ns, v):
    o = Odometry()
    stamp(o.header, ns)
    o.header.frame_id, o.child_frame_id = 'odom', 'base_footprint'
    o.twist.twist.linear.x, o.twist.twist.linear.y = float(v['vx']), float(v['vy'])
    o.twist.twist.angular.z = float(v.get('wz', 0.0))
    cov = [0.0] * 36
    cov[0], cov[7], cov[35] = v['var_vx'], v['var_vy'], v.get('var_wz', 1.0)
    for i in (14, 21, 28):
        cov[i] = 1.0
    o.twist.covariance = cov
    o.pose.covariance = [1.0e3 if i % 7 == 0 else 0.0 for i in range(36)]
    o.pose.pose.orientation.w = 1.0
    return o


if __name__ == '__main__':
    main()
