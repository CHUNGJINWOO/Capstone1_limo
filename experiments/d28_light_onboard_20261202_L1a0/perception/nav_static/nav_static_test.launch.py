"""[Claude-05 12-02 밤] 정적 지도 NAV 모드의 Nav2 설정 시험용 launch(격리 모의 전용, 실차 launch 아님).
구성: 정적 TF · EKF(ekf_light.yaml) · map_server · AMCL(Agent localization_worker와 같은 값) · lifecycle(localization) ·
Nav2 6노드(config/nav2_light_nav.yaml) · lifecycle(navigation, 6노드만) · rotation_escape(읽기 전용 사용).
**light_safety는 없다**(모의 바퀴가 /cmd_vel_checked를 직접 받음) — 안전 계층 시험이 아님.
인자: nav2_params, map(yaml 경로), ekf_params, repo_d28(d28 폴더), amcl_yaml"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

NAV_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'velocity_smoother', 'collision_monitor']
AMCL = dict(alpha1=.2, alpha2=.2, alpha3=.2, alpha4=.2, alpha5=.2, base_frame_id='base_footprint', beam_skip_distance=.5,
            beam_skip_error_threshold=.9, beam_skip_threshold=.3, do_beamskip=False, global_frame_id='map', lambda_short=.1,
            laser_likelihood_max_dist=2.0, laser_max_range=100.0, laser_min_range=-1.0, laser_model_type='likelihood_field',
            max_beams=60, max_particles=2000, min_particles=500, odom_frame_id='odom', pf_err=.05, pf_z=.99,
            recovery_alpha_fast=0.0, recovery_alpha_slow=0.0, resample_interval=1,
            robot_model_type='nav2_amcl::DifferentialMotionModel', save_pose_rate=.5, sigma_hit=.2, tf_broadcast=True,
            transform_tolerance=1.0, update_min_a=.2, update_min_d=.25, z_hit=.5, z_max=.05, z_rand=.5, z_short=.05,
            scan_topic='scan', set_initial_pose=False)   # web/bundle4 localization_worker.py AMCL_KEYS와 같은 값


def setup(context):
    g = lambda k: LaunchConfiguration(k).perform(context)
    off = {'use_sim_time': False}
    nav_params = RewrittenYaml(source_file=g('nav2_params'), param_rewrites={'use_sim_time': 'false'}, convert_types=True)
    tf = lambda name, args: Node(package='tf2_ros', executable='static_transform_publisher', name=name, arguments=args, parameters=[off])
    nav = lambda pkg, exe, name, remap=(): Node(package=pkg, executable=exe, name=name, output='screen', parameters=[nav_params], remappings=list(remap))
    amcl_yaml = g('amcl_yaml')
    return [
        tf('static_tf_base_footprint_to_base_link', ['--z', '0.16', '--frame-id', 'base_footprint', '--child-frame-id', 'base_link']),
        tf('static_tf_base_to_laser', ['--x', '0.103', '--z', '-0.034', '--frame-id', 'base_link', '--child-frame-id', 'laser_link']),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', parameters=[g('ekf_params'), off]),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': g('map'), 'use_sim_time': False}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=[amcl_yaml]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization', output='screen',
             parameters=[off, {'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        nav('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav('nav2_planner', 'planner_server', 'planner_server'),
        nav('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        nav('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_smoothed')]),
        nav('nav2_collision_monitor', 'collision_monitor', 'collision_monitor'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation', output='screen',
             parameters=[off, {'autostart': True, 'node_names': NAV_NODES, 'bond_timeout': 4.0}]),
        ExecuteProcess(cmd=['python3', '-s', '-B', os.path.join(g('repo_d28'), 'safety', 'rotation_escape_node.py'), '--ros-args', '-p', 'use_sim_time:=false'],
                       output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value='') for k in ('nav2_params', 'map', 'ekf_params', 'repo_d28', 'amcl_yaml')]
                              + [OpaqueFunction(function=setup)])
