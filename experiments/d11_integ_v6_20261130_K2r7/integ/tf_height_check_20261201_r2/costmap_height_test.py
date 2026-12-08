"""[TF 높이 점검] 같은 합성 /scan을 두고 base_footprint→base_link 높이만 바꿔 Nav2 ObstacleLayer의 표시 칸을 센다.

실행(격리 netns 안에서만): costmap_height_test.py <사례 이름> <base_z> [scan 원천 min_obstacle_height|-] [층 min_obstacle_height|-]
합성 입력: laser_link는 base_link에서 (0.103, 0, -0.034) — 실차 기록의 TF와 같다. 전방 ±110°, 거리 1.0 m의 호.
합격선이 아니라 비교 시험이다. 양성 대조는 레이저가 바닥 기준 위에 있는 사례다.
"""
import math
import os
import subprocess
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

name, base_z = sys.argv[1], float(sys.argv[2])
min_h = sys.argv[3] if len(sys.argv) > 3 and sys.argv[3] != '-' else None
# 층 수준의 같은 이름 값(기본 0.0)도 따로 거를 수 있어 별도로 바꿔 본다.
layer_h = sys.argv[4] if len(sys.argv) > 4 and sys.argv[4] != '-' else None

# 장애물 층의 scan 설정은 실차 Central 실행 d13real_180901의 local_costmap과 같다(min_obstacle_height 미지정).
params = '''/**:
  ros__parameters:
    global_frame: odom
    robot_base_frame: base_footprint
    rolling_window: true
    width: 4
    height: 4
    resolution: 0.05
    robot_radius: 0.18
    update_frequency: 5.0
    publish_frequency: 5.0
    always_send_full_costmap: true
    use_sim_time: false
    plugins: ["obstacle_layer"]
    obstacle_layer:
      plugin: nav2_costmap_2d::ObstacleLayer
      enabled: true
      observation_sources: scan
      scan:
        topic: /scan
        max_obstacle_height: 2.0
        clearing: true
        marking: true
        data_type: LaserScan
        raytrace_max_range: 4.0
        raytrace_min_range: 0.0
        obstacle_max_range: 3.5
        obstacle_min_range: 0.0
'''
if min_h is not None:
    params += '        min_obstacle_height: %s\n' % float(min_h)
if layer_h is not None:
    params = params.replace('      enabled: true\n', '      enabled: true\n      min_obstacle_height: %s\n' % float(layer_h))
tmp = tempfile.mkdtemp(prefix='tfh_')
open(tmp + '/p.yaml', 'w').write(params)
log = open(tmp + '/costmap.log', 'w')
proc = subprocess.Popen(['/opt/ros/humble/lib/nav2_costmap_2d/nav2_costmap_2d', '--ros-args', '--params-file', tmp + '/p.yaml'],
                        stdout=log, stderr=subprocess.STDOUT)
rclpy.init()
node = rclpy.create_node('tf_height_probe')
static, dyn = StaticTransformBroadcaster(node), TransformBroadcaster(node)


def tf(parent, child, x, z):
    t = TransformStamped()
    t.header.stamp = node.get_clock().now().to_msg()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.z = x, z
    t.transform.rotation.w = 1.0
    return t


static.sendTransform([tf('base_footprint', 'base_link', 0.0, base_z), tf('base_link', 'laser_link', 0.103, -0.034)])
scan_pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
grids = []
node.create_subscription(OccupancyGrid, '/costmap/costmap', grids.append,
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))


def tick():
    dyn.sendTransform(tf('odom', 'base_footprint', 0.0, 0.0))
    s = LaserScan()
    s.header.stamp = node.get_clock().now().to_msg()
    s.header.frame_id = 'laser_link'
    s.angle_min, s.angle_max = math.radians(-110), math.radians(110)
    s.angle_increment = (s.angle_max - s.angle_min) / 243
    s.range_min, s.range_max = 0.1, 12.0
    s.ranges = [1.0] * 244
    scan_pub.publish(s)


node.create_timer(0.1, tick)
client = node.create_client(ChangeState, '/costmap/costmap/change_state')
rc = 1
try:
    if not client.wait_for_service(timeout_sec=15):
        raise RuntimeError('costmap 서비스 없음')
    for transition in (1, 3):      # configure, activate
        req = ChangeState.Request()
        req.transition.id = transition
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=15)
        if not fut.done() or not fut.result().success:
            raise RuntimeError('lifecycle %d 실패' % transition)
    end = time.monotonic() + 8
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not grids:
        raise RuntimeError('costmap 미수신 (UNCERTAIN)')
    g = grids[-1]
    lethal = sum(1 for v in g.data if v == 100)
    print('CASE=%s base_z=%.3f laser_z=%.3f scan_min_h=%s layer_min_h=%s grids=%d lethal_cells=%d'
          % (name, base_z, base_z - 0.034, min_h or 'default', layer_h or 'default', len(grids), lethal))
    rc = 0
finally:
    proc.terminate()
    try:
        proc.wait(5)
    except subprocess.TimeoutExpired:
        proc.kill()
    log.close()
    open(os.path.join(os.path.dirname(os.path.abspath(__file__)), name + '_costmap.log'), 'w').write(open(tmp + '/costmap.log').read())
    node.destroy_node()
    rclpy.shutdown()
sys.exit(rc)
