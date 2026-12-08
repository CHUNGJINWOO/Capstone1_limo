"""[온보드 무주행 부하 시험] 스택을 네 묶음으로 나눠 하나씩 더 띄운다(재기동 없이 누적).

학습 메모: sensors → slam(ICP odom 포함: SLAM에는 odom TF가 필요하다) → ekf → navdepth.
  * limo_base(모터 드라이버)는 어떤 묶음에도 없다. 바퀴 odom·IMU가 없으므로 EKF는 ICP 입력만 받는다(부하 측정용, 기능 검증 아님).
  * Nav2 속도 출력은 감시 노드 → Safety Gate → /cmd_vel_locked 로만 간다. 목표(goal)는 보내지 않는다.
"""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource as Src
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

HERE = os.path.dirname(os.path.abspath(__file__))


def setup(context):
    g = lambda k: LaunchConfiguration(k).perform(context)
    group = g('group')
    tf = lambda name, args: Node(package='tf2_ros', executable='static_transform_publisher', name=name, arguments=args)
    if group == 'sensors':
        return [
            tf('static_tf_base_footprint_to_base_link', ['--z', g('base_footprint_z'), '--frame-id', 'base_footprint', '--child-frame-id', 'base_link']),
            IncludeLaunchDescription(Src(os.path.join(share('ydlidar_ros2_driver'), 'launch', 'ydlidar.launch.py'))),
            IncludeLaunchDescription(Src(os.path.join(share('limo_description'), 'launch', 'load_urdf.launch.py'))),
            tf('static_tf_base_to_camera', ['--x', '0.084', '--z', g('camera_z'), '--roll', g('camera_roll'), '--pitch', g('camera_pitch'),
                                            '--frame-id', 'base_link', '--child-frame-id', 'camera_link']),
            IncludeLaunchDescription(Src(os.path.join(share('astra_camera'), 'launch', 'dabai.launch.py'))),
        ]
    if group == 'slam':
        return [
            Node(package='limo_capstone', executable='lidar_scan_matcher_odom_node', name='lidar_scan_matcher_odom_node', parameters=[{'use_sim_time': False}]),
            Node(package='limo_capstone', executable='odom_tf_relay_node', name='odom_tf_relay_node',
                 parameters=[{'active_odom_topic': '/odometry/lidar_odom', 'nav2_odom_topic': '/odom_nav2', 'odom_frame': 'odom',
                              'base_frame': 'base_footprint', 'use_sim_time': False}]),
            IncludeLaunchDescription(Src(os.path.join(share('slam_toolbox'), 'launch', 'online_async_launch.py')),
                                     launch_arguments={'use_sim_time': 'false', 'slam_params_file': os.path.join(HERE, 'integrated_slam_params.yaml')}.items()),
        ]
    if group == 'ekf':
        # TF는 relay 하나만 낸다: EKF의 TF 발행은 끈다(중복 방송 금지).
        return [Node(package='robot_localization', executable='ekf_node', name='ekf_f5_improved_node',
                     parameters=[os.path.join(HERE, 'fusion_f5_improved.yaml'), {'publish_tf': False, 'use_sim_time': False}],
                     remappings=[('odometry/filtered', '/odometry/f5_improved')])]
    if group == 'navdepth':
        gate = ['python3', '-s', '-u', os.path.join(HERE, 'stall_detector_node_v6s1.py'), '--ros-args', '-r', '__node:=stall_detector_node',
                '-r', '/cmd_vel:=/cmd_vel_locked']
        for k, v in {'enable_auto_reverse': 'false', 'enable_auto_rotate_recovery': 'false', 'require_operator_unlatch': 'true',
                     'latch_safety_faults': 'true', 'depth_mode': 'required', 'estimator_odom_topic': '/odom_nav2',
                     'input_exclusive_publishers': "['collision_monitor']", 'use_sim_time': 'false'}.items():
            gate += ['-p', '%s:=%s' % (k, v)]
        return [
            Node(package='limo_depth_obstacles', executable='depth_obstacle_filter_node', name='depth_obstacle_filter',
                 parameters=[{'use_sim_time': False, 'height_frame': 'base_footprint', 'input_topic': '/camera/depth/points',
                              'point_stride': 4, 'processing_hz': 4.0, 'data_timeout_sec': 0.75}]),
            GroupAction([SetRemap(src='cmd_vel_smoothed', dst='/cmd_vel_pre_monitor'),
                         SetRemap(src='behavior_server:cmd_vel', dst='/cmd_vel_pre_monitor'),
                         SetRemap(src='odom', dst='/odom_nav2'), SetRemap(src='/odom', dst='/odom_nav2'),
                         IncludeLaunchDescription(Src(os.path.join(share('nav2_bringup'), 'launch', 'navigation_launch.py')),
                                                  launch_arguments={'use_sim_time': 'false', 'autostart': 'true',
                                                                    'params_file': os.path.join(HERE, 'integrated_nav2_params.yaml')}.items())]),
            Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
                 parameters=[os.path.join(HERE, 'collision_monitor_onboard.yaml')]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_collision',
                 parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': ['collision_monitor']}]),
            ExecuteProcess(cmd=gate, output='screen'),
        ]
    raise RuntimeError('group must be sensors|slam|ekf|navdepth')


def generate_launch_description():
    args = [DeclareLaunchArgument('group')] + [DeclareLaunchArgument(k, default_value=v) for k, v in
            (('base_footprint_z', '0.0'), ('camera_z', '0.03'), ('camera_roll', '0.0'), ('camera_pitch', '0.0'))]
    return LaunchDescription(args + [OpaqueFunction(function=setup)])
