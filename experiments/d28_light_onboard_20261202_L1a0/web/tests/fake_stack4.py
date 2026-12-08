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
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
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
    nav, ctrl, sens = Node('bt_navigator'), Node('controller_server'), Node('sensors')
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
    plan_pub = nav.create_publisher(Path, '/plan', 1)
    plan_state = {'last': 0.0, 'n': 0}

    def publish_plan(goal_x):
        now = time.monotonic()
        if now - plan_state['last'] < 1.0:
            return
        plan_state['last'] = now
        m = Path(); m.header.frame_id = 'map'; m.header.stamp = nav.get_clock().now().to_msg()
        for i in range(160):                                      # 160점 → Agent가 40점 이하로 줄여야 한다
            p = PoseStamped(); p.header.frame_id = 'map'; p.pose.position.x = 0.01 * i * goal_x / 1.6; p.pose.position.y = 0.005 * i; p.pose.orientation.w = 1.0
            m.poses.append(p)
        plan_pub.publish(m)
    for owner, svc in ((nav, '/global_costmap/clear_entirely_global_costmap'), (ctrl, '/local_costmap/clear_entirely_local_costmap')):
        owner.create_service(ClearEntireCostmap, svc, (lambda name: (lambda req, res: (event('costmap_clear', which=name), res)[1]))(svc))

    def execute(handle):
        gid = bytes(handle.goal_id.uuid).hex(); event('goal_started', goal=gid)
        end = time.monotonic() + 120
        while time.monotonic() < end:
            if not handle.is_cancel_requested:                 # 목표가 살아 있는 동안 Nav2처럼 속도를 낸다(20 Hz)
                publish_plan(1.6)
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
    for n in (nav, ctrl, sens):
        ex.add_node(n)
    ex.spin()


if __name__ == '__main__':
    main()
