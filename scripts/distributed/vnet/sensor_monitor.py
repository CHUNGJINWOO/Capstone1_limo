"""가상망 Central 쪽 센서 링크 감시 — 원본 보존·유실·순서·지연·단절을 토픽별로 집계한다(관측 전용, 메시지 무변경).

지연: 두 netns는 같은 커널 시계를 쓰므로 (수신 시각 − header.stamp)가 **편도 전송+수신 처리 지연**이다(가상망에서만 유효;
실제 호스트 간에는 시계 오차가 섞인다). 처리 지연(콜백 소요)은 따로 잰다.
유실·순서: stamp에서 순번 k = round((stamp − t0)/주기)를 복원한다(t0는 첫 수신의 k로 정렬). k가 줄면 순서 바뀜, 같으면 중복.
출력: 마지막 줄 MONITOR_JSON {...}
"""
import json
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0
COV = [0.01 * (i + 1) for i in range(36)]
PER = {"/scan": 0.1, "/imu": 0.01, "/odom": 0.02}


class Track:
    def __init__(self, period):
        self.period, self.seen, self.lat, self.proc, self.arr = period, set(), [], [], []
        self.reorder = self.dup = self.bad_content = 0
        self.last_k = None

    def add(self, st, ok, t_cb0):
        now = time.time()
        k = round(st / self.period)
        if k in self.seen:
            self.dup += 1
        elif self.last_k is not None and k < self.last_k:
            self.reorder += 1
        self.seen.add(k)
        self.last_k = k if self.last_k is None else max(self.last_k, k)
        self.lat.append((now - st) * 1000)
        self.arr.append(now)
        self.bad_content += 0 if ok else 1
        self.proc.append((time.perf_counter() - t_cb0) * 1000)

    def report(self):
        import statistics as s
        if not self.seen:
            return {"received": 0}
        exp = max(self.seen) - min(self.seen) + 1
        lat = sorted(self.lat)
        q = lambda p: round(lat[min(len(lat) - 1, int(p * (len(lat) - 1)))], 2)
        gaps = [b - a for a, b in zip(self.arr, self.arr[1:])]
        return {"received": len(self.seen), "expected_in_span": exp, "lost": exp - len(self.seen),
                "loss_pct": round(100 * (exp - len(self.seen)) / exp, 2), "reordered": self.reorder, "duplicates": self.dup,
                "content_mismatch": self.bad_content, "lat_ms": {"p50": q(0.5), "p95": q(0.95), "p99": q(0.99), "max": round(lat[-1], 2)},
                "proc_ms_p95": round(sorted(self.proc)[int(0.95 * (len(self.proc) - 1))], 3),
                "max_gap_ms": round(max(gaps) * 1000, 1) if gaps else None, "mean_gap_ms": round(s.mean(gaps) * 1000, 2) if gaps else None}


def main():
    rclpy.init()
    n = rclpy.create_node("central_sensor_monitor")
    tr = {k: Track(v) for k, v in PER.items()}
    tfs = []

    def st(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_scan(m):
        t = time.perf_counter(); tr["/scan"].add(st(m), m.header.frame_id == "laser_link" and len(m.ranges) == 244, t)

    def on_imu(m):
        t = time.perf_counter()
        ok = m.header.frame_id == "imu_link" and list(m.orientation_covariance) == COV[:9] and list(m.linear_acceleration_covariance) == COV[18:27]
        tr["/imu"].add(st(m), ok, t)

    def on_odom(m):
        t = time.perf_counter()
        ok = m.header.frame_id == "odom" and m.child_frame_id == "base_footprint" and list(m.pose.covariance) == COV
        tr["/odom"].add(st(m), ok, t)

    n.create_subscription(LaserScan, "/scan", on_scan, QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    n.create_subscription(Imu, "/imu", on_imu, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    n.create_subscription(Odometry, "/odom", on_odom, QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
    n.create_subscription(TFMessage, "/tf_static", lambda m: tfs.append(m), QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                                                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = time.time() + DUR
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.01)
    out = {k: v.report() for k, v in tr.items()}
    out["/tf_static"] = {"received": len(tfs), "laser_x": tfs[0].transforms[0].transform.translation.x if tfs else None}
    print("MONITOR_JSON " + json.dumps(out), flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
