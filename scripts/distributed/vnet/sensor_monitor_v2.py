"""가상망 Central 쪽 센서 감시 v2 — v1(sensor_monitor.py)과 같은 구독·QoS·내용 검사에 **표본별 원자료 기록**을 더한다.

v1과 달리 요약은 여기서 하지 않고, 수신 표본마다 (토픽, 순번 k, stamp, 수신 시각, 내용 일치)를 CSV로 남긴다 → 단절 시각을 아는
분석기(analyze_vnet2.py)가 Data Age·오래된 샘플·백로그·복구 시간을 나중에 계산한다(측정과 해석 분리).
시계: 두 netns는 같은 커널 시계 → (수신 − stamp) = 편도 전달 지연 + 발행 지연 = Data Age (가상망에서만 유효).
사용: python3 sensor_monitor_v2.py <초> <원자료.csv>
"""
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage

DUR = float(sys.argv[1])
OUT = sys.argv[2]
COV = [0.01 * (i + 1) for i in range(36)]
PER = {"/scan": 0.1, "/imu": 0.01, "/odom": 0.02}


def main():
    rclpy.init()
    n = rclpy.create_node("central_sensor_monitor_v2")
    rows = []

    def st(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def rec(topic, m, ok):
        now = time.time()
        s = st(m)
        rows.append(f"{topic},{round(s / PER[topic])},{s:.6f},{now:.6f},{int(ok)}\n")

    n.create_subscription(LaserScan, "/scan", lambda m: rec("/scan", m, m.header.frame_id == "laser_link" and len(m.ranges) == 244),
                          QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    n.create_subscription(Imu, "/imu", lambda m: rec("/imu", m, m.header.frame_id == "imu_link" and list(m.orientation_covariance) == COV[:9]
                                                     and list(m.linear_acceleration_covariance) == COV[18:27]),
                          QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    n.create_subscription(Odometry, "/odom", lambda m: rec("/odom", m, m.header.frame_id == "odom" and m.child_frame_id == "base_footprint"
                                                           and list(m.pose.covariance) == COV),
                          QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
    tfs = []
    n.create_subscription(TFMessage, "/tf_static", lambda m: tfs.append(time.time()),
                          QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = time.time() + DUR
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.01)
    with open(OUT, "w") as fh:
        fh.write("topic,k,stamp,recv,ok\n")
        fh.writelines(rows)
        fh.write(f"/tf_static,0,0,{tfs[0] if tfs else 0},{int(bool(tfs))}\n")
    print(f"MONITOR_V2_DONE rows={len(rows)} tf_static={len(tfs)}", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
