"""[시험 전용 2026-11-30 Claude-03] 오프라인 SLAM용 /scan → /scan_slam 중계. Central 그래프(central_ingress.py)가 쓰는 같은
scan_normalizer_core.normalize(기본 인자: 244빔 고정 격자, 가장 가까운 원 빔 복사, 보간 없음)를 불러 빔 수를 고정한다.
왜: Karto는 첫 스캔의 빔 수만 받아들이고 YDLidar는 242~250빔을 낸다(s1에서 대부분 버려져 지도가 비었다).
사용: python3 scan_norm_relay.py <scan_normalizer_core.py 경로> --ros-args -p use_sim_time:=true"""
import importlib.util
import sys
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

spec = importlib.util.spec_from_file_location('scan_normalizer_core', sys.argv[1])
core = importlib.util.module_from_spec(spec); spec.loader.exec_module(core)
rclpy.init(args=sys.argv)
node = rclpy.create_node('d6_scan_norm_relay')
pub = node.create_publisher(LaserScan, '/scan_slam', 10)
count = {'in': 0}


def cb(m):
    # [학습 주석] 헤더(시각·frame)와 거리 범위는 그대로 두고 각도 격자만 바꾼다. 값은 원 빔에서 복사만 한다.
    r = core.normalize(m.angle_min, m.angle_increment, list(m.ranges), list(m.intensities), m.scan_time)
    o = LaserScan(); o.header = m.header; o.range_min = m.range_min; o.range_max = m.range_max; o.scan_time = m.scan_time
    o.angle_min = r['angle_min']; o.angle_max = r['angle_max']; o.angle_increment = r['angle_increment']
    o.time_increment = r['time_increment']; o.ranges = r['ranges']; o.intensities = r['intensities']
    pub.publish(o); count['in'] += 1


node.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
try:
    rclpy.spin(node)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
print('relayed', count['in'], flush=True)
node.destroy_node(); rclpy.try_shutdown()
