#!/usr/bin/env python3
"""격리 예행 전용 가짜 센서(/scan·depth camera_info·points·정적 TF). 실차에서는 쓰지 않는다."""
import math
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, LaserScan, PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster
import struct

rclpy.init()
n = rclpy.create_node('mock_sensors')
st = StaticTransformBroadcaster(n)
tfs = []
for c, z in (('laser_link', 0.11), ('base_link', 0.15), ('camera_link', 0.19), ('camera_depth_optical_frame', 0.19)):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = n.get_clock().now().to_msg(), 'base_footprint', c
    t.transform.translation.z, t.transform.rotation.w = z, 1.0
    tfs.append(t)
st.sendTransform(tfs)
ps = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
pi = n.create_publisher(CameraInfo, '/camera/depth/camera_info', qos_profile_sensor_data)
pp = n.create_publisher(PointCloud2, '/camera/depth/points', qos_profile_sensor_data)
pts = b''.join(struct.pack('<fff', 1.0, y * 0.01, 0.1) for y in range(-50, 50))


def tick():
    now = n.get_clock().now().to_msg()
    s = LaserScan()
    s.header.stamp, s.header.frame_id = now, 'laser_link'
    s.angle_min, s.angle_max, s.angle_increment = -math.pi, math.pi, math.radians(1.0)
    s.range_min, s.range_max, s.scan_time = 0.05, 12.0, 0.1
    s.ranges = [min(2.0 / max(abs(math.cos(math.radians(i - 180))), 1e-3), 3.0 / max(abs(math.sin(math.radians(i - 180))), 1e-3)) for i in range(361)]
    ps.publish(s)
    i = CameraInfo()
    i.header.stamp, i.header.frame_id = now, 'camera_depth_optical_frame'
    pi.publish(i)
    c = PointCloud2()
    c.header.stamp, c.header.frame_id = now, 'base_footprint'
    c.height, c.width, c.point_step, c.row_step, c.is_dense = 1, 100, 12, 1200, True
    c.fields = [PointField(name=k, offset=4 * j, datatype=PointField.FLOAT32, count=1) for j, k in enumerate('xyz')]
    c.data = pts
    pp.publish(c)


n.create_timer(0.1, tick)
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
