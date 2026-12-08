#!/usr/bin/env python3
"""[Claude-04 D28] 격리 시험용 모의 온보드 스택: slam_toolbox(/map·TF·serialize), bt_navigator(NavigateToPose),
controller_server(FollowPath, 대기), 센서(/scan·/odom·limo_status). 실제 SLAM·Nav2·센서가 아니다."""
import json, os, threading, time
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from nav2_msgs.action import FollowPath, NavigateToPose
from slam_toolbox.srv import SerializePoseGraph
from tf2_ros import TransformBroadcaster
from limo_msgs.msg import LimoStatus

EV = os.environ['E2E_EVENTS']
lock = threading.Lock()


def event(kind, **kw):
    with lock, open(EV, 'a') as f:
        f.write(json.dumps(dict(t=time.monotonic(), kind=kind, **kw)) + '\n')


def main():
    rclpy.init()
    slam, nav, ctrl, sens = Node('slam_toolbox'), Node('bt_navigator'), Node('controller_server'), Node('sensors')
    pub_map = slam.create_publisher(OccupancyGrid, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    br = TransformBroadcaster(slam)

    def tf(parent, child):
        t = TransformStamped(); t.header.stamp = slam.get_clock().now().to_msg(); t.header.frame_id = parent
        t.child_frame_id = child; t.transform.rotation.w = 1.0
        return t

    def send_map():
        g = OccupancyGrid(); g.header.frame_id = 'map'; g.header.stamp = slam.get_clock().now().to_msg()
        g.info.resolution = 0.05; g.info.width, g.info.height = 40, 30; g.info.origin.orientation.w = 1.0
        g.data = [100 if (x in (0, 39) or y in (0, 29)) else 0 for y in range(30) for x in range(40)]
        pub_map.publish(g)
    slam.create_timer(1.0, send_map)
    slam.create_timer(0.05, lambda: br.sendTransform([tf('map', 'odom'), tf('odom', 'base_footprint')]))

    def serialize(req, res):
        for ext in ('posegraph', 'data'):
            with open(req.filename + '.' + ext, 'wb') as f:
                f.write(b'fake-' + ext.encode())
        res.result = 0
        return res
    slam.create_service(SerializePoseGraph, '/slam_toolbox/serialize_map', serialize)

    scan, odom, limo = (sens.create_publisher(LaserScan, '/scan', qos_profile_sensor_data),
                        sens.create_publisher(Odometry, '/odom', 10), sens.create_publisher(LimoStatus, '/limo_status', 10))
    volt = {'v': 11.6}
    sens.create_subscription(Bool, '/test/nan_voltage', lambda m: volt.update(v=float('nan') if m.data else 11.6), 10)

    def send_scan():
        m = LaserScan(); m.header.stamp = sens.get_clock().now().to_msg(); m.header.frame_id = 'laser_link'
        m.angle_min, m.angle_max, m.angle_increment, m.range_min, m.range_max = -1.5, 1.5, 0.01, 0.1, 8.0
        m.ranges = [2.0] * 301; scan.publish(m)

    def send_odom():
        m = Odometry(); m.header.stamp = sens.get_clock().now().to_msg(); m.header.frame_id = 'odom'; m.pose.pose.orientation.w = 1.0
        odom.publish(m)
    sens.create_timer(0.1, send_scan); sens.create_timer(0.05, send_odom)
    sens.create_timer(0.5, lambda: limo.publish(LimoStatus(battery_voltage=volt['v'])))

    vel = [nav.create_publisher(Twist, t, 1) for t in ('/cmd_vel_nav', '/cmd_vel_checked')]

    def execute(handle):
        gid = bytes(handle.goal_id.uuid).hex(); event('goal_started', goal=gid)
        end = time.monotonic() + 120
        while time.monotonic() < end:
            if not handle.is_cancel_requested:                 # 목표가 살아 있는 동안 Nav2처럼 속도를 낸다(20 Hz)
                t = Twist(); t.linear.x = 0.1
                for p in vel:
                    p.publish(t)
            if handle.is_cancel_requested:
                handle.canceled(); event('goal_canceled', goal=gid); return NavigateToPose.Result()
            time.sleep(0.05)
        handle.abort(); return NavigateToPose.Result()
    g1, g2 = ReentrantCallbackGroup(), ReentrantCallbackGroup()
    ActionServer(nav, NavigateToPose, 'navigate_to_pose', execute_callback=execute, callback_group=g1,
                 goal_callback=lambda _: GoalResponse.ACCEPT, cancel_callback=lambda _: CancelResponse.ACCEPT)
    ActionServer(ctrl, FollowPath, 'follow_path', execute_callback=lambda h: FollowPath.Result(), callback_group=g2)
    ex = MultiThreadedExecutor(num_threads=8)
    for n in (slam, nav, ctrl, sens):
        ex.add_node(n)
    ex.spin()


if __name__ == '__main__':
    main()
