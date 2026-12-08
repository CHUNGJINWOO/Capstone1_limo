"""가상망 Edge 쪽 합성 센서 발행기 — 실차와 같은 주기·QoS로 /scan, /imu, /odom, /tf_static을 낸다.

주기·QoS는 q13 실측표(RATES.md)를 따른다: /scan 10 Hz BestEffort(KeepLast 5), /imu 100 Hz Reliable(KeepLast 10),
/odom 50 Hz Reliable(KeepLast 50). 모든 센서에 같은 정책을 강제하지 않는다.
header.stamp는 t0 + k·주기로 정확히 찍는다 → 수신 쪽이 stamp만으로 순번 k를 복원해 유실·순서 바뀜을 센다(메시지 내용 무변경).
frame_id·covariance는 정해진 값으로 채워 수신 쪽이 보존 여부를 확인한다.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
COV = [0.01 * (i + 1) for i in range(36)]


def stamp(m, t):
    m.header.stamp.sec, m.header.stamp.nanosec = int(t), int(round((t - int(t)) * 1e9)) % 1_000_000_000


def main():
    rclpy.init()
    n = rclpy.create_node("edge_sensor_pub")
    p_scan = n.create_publisher(LaserScan, "/scan", QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    p_imu = n.create_publisher(Imu, "/imu", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    p_odom = n.create_publisher(Odometry, "/odom", QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
    p_tfs = n.create_publisher(TFMessage, "/tf_static", QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                                   durability=DurabilityPolicy.TRANSIENT_LOCAL))
    ts = TransformStamped()
    ts.header.frame_id, ts.child_frame_id = "base_footprint", "laser_link"
    ts.transform.translation.x, ts.transform.rotation.w = 0.103, 1.0
    p_tfs.publish(TFMessage(transforms=[ts]))
    time.sleep(2.0)  # discovery
    t0 = math.ceil(time.time()) + 0.5
    nxt = {"scan": 0, "imu": 0, "odom": 0}
    per = {"scan": 0.1, "imu": 0.01, "odom": 0.02}
    end = t0 + DUR
    while time.time() < end:
        now = time.time()
        for k in ("imu", "odom", "scan"):
            t = t0 + nxt[k] * per[k]
            if now >= t:
                if k == "scan":
                    m = LaserScan(); m.header.frame_id = "laser_link"; m.angle_min, m.angle_max = -math.pi, math.pi
                    m.angle_increment = 2 * math.pi / 243; m.range_min, m.range_max, m.scan_time = 0.12, 12.0, 0.1
                    m.ranges = [2.0 + 0.1 * math.sin(i * 0.1 + nxt[k]) for i in range(244)]; stamp(m, t); p_scan.publish(m)
                elif k == "imu":
                    m = Imu(); m.header.frame_id = "imu_link"; m.orientation.w = 1.0
                    m.orientation_covariance = COV[:9]; m.angular_velocity_covariance = COV[9:18]; m.linear_acceleration_covariance = COV[18:27]
                    stamp(m, t); p_imu.publish(m)
                else:
                    m = Odometry(); m.header.frame_id, m.child_frame_id = "odom", "base_footprint"
                    m.pose.pose.orientation.w = 1.0; m.pose.covariance = COV; m.twist.covariance = COV
                    stamp(m, t); p_odom.publish(m)
                nxt[k] += 1
        time.sleep(0.0005)
    print(f"PUB_DONE t0={t0} sent={nxt}", flush=True)
    time.sleep(1.0)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
