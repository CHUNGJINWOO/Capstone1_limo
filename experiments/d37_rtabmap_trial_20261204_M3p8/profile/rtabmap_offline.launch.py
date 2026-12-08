"""[노트북 오프라인] 기록 재생용: rgbd_sync + rtabmap. 매개변수는 rtabmap_trial.launch.py 의 것을 그대로 쓴다.

두 후보
  odom:=ekf  기록에 있는 odom(odom_topic, 기본 /odometry/filtered)과 TF 를 그대로 쓴다.
  odom:=vo   rtabmap_odom 의 rgbd_odometry 가 RGB-D 로 odom 을 새로 계산하고 odom→base_footprint TF 를 낸다.
             이때 기록 속 odom TF 는 복원 중계(--drop-odom-tf)에서 걸러야 발행자가 하나가 된다.
use_scan:=false 면 LiDAR 없이 RGB-D 만 쓴다.
"""
import importlib.util
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

spec = importlib.util.spec_from_file_location('trial', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rtabmap_trial.launch.py'))
T = importlib.util.module_from_spec(spec)
spec.loader.exec_module(T)


def setup(context):
    g = lambda k: LaunchConfiguration(k).perform(context)
    db = os.path.abspath(g('db'))
    if os.path.exists(db) or not db.endswith('.db'):
        raise RuntimeError('db:=<아직 없는 .db> 가 필요합니다: ' + db)
    mode, scan = g('odom'), g('use_scan') == 'true'
    if mode not in ('ekf', 'vo'):
        raise RuntimeError('odom:=ekf|vo')
    sim = {'use_sim_time': True}
    sync = dict(sim, approx_sync=True, approx_sync_max_interval=0.02, qos=1, qos_camera_info=1)
    main = dict(T.RTAB, **sim, **{'frame_id': 'base_footprint', 'map_frame_id': 'map', 'subscribe_depth': False, 'subscribe_rgb': False,
                                  'subscribe_rgbd': True, 'subscribe_scan': scan, 'approx_sync': True, 'qos_scan': 2, 'qos_odom': 1,
                                  'publish_tf': True, 'database_path': db})
    if not scan:                                       # LiDAR 가 없으면 영상 정합, 지도는 깊이만
        main.update({'Reg/Strategy': '0', 'Grid/Sensor': '1', 'RGBD/NeighborLinkRefining': 'false'})
    remap = [('rgb/image', T.RGB), ('depth/image', T.DEPTH), ('rgb/camera_info', T.INFO)]
    odom_topic = '/rtabmap/vo_odom' if mode == 'vo' else g('odom_topic')
    nodes = [Node(package='rtabmap_sync', executable='rgbd_sync', name='rgbd_sync', namespace='rtabmap', output='screen', parameters=[sync], remappings=remap),
             Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', namespace='rtabmap', output='screen', parameters=[main],
                  remappings=[('scan', '/scan'), ('odom', odom_topic)])]
    if mode == 'vo':
        vo = dict(sim, frame_id='base_footprint', odom_frame_id='odom', publish_tf=True, subscribe_rgbd=True, qos=1, **{'Reg/Force3DoF': 'true'})
        nodes.append(Node(package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry', namespace='rtabmap', output='screen',
                          parameters=[vo], remappings=[('odom', odom_topic)]))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in
                              (('db', ''), ('odom', 'ekf'), ('odom_topic', '/odometry/filtered'), ('use_scan', 'true'))]
                             + [OpaqueFunction(function=setup)])
