"""정지 장면 시뮬: Gazebo 서버 + 로봇 모델(차동 sim 모델, 이동 명령 없음) + clock·depth 브리지 + 카메라 정적 TF + 관측 노드.
인자: world(필수), spawn_z, publish_gate(false). 구동 토픽(/cmd_vel)은 브리지하지 않는다. 시뮬 전용."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent


def generate_launch_description():
    pkg = get_package_share_directory('limo_capstone')
    model = os.path.join(pkg, 'models', 'limo_eval_diff', 'model.sdf')
    sim = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('world'),
        DeclareLaunchArgument('spawn_z', default_value='0.35'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', os.path.join(pkg, 'models')),
        ExecuteProcess(cmd=['ign', 'gazebo', '-r', '-s', LaunchConfiguration('world'), '-v', '2'], output='screen'),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'cliff_world', '-file', model, '-name', 'limo', '-x', '0', '-y', '0',
                        '-z', LaunchConfiguration('spawn_z'), '-Y', '0']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock', '/camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image']),
        # base_footprint → depth_camera_link: sim launch의 base_link(0,0,0.15) + (0.12,0,-0.02)과 같은 값
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_depth',
             arguments=['0.12', '0.0', '0.13', '0', '0', '0', 'base_footprint', 'depth_camera_link'], parameters=[sim]),
        ExecuteProcess(cmd=['python3', '-s', '-B', str(HERE.parent / 'cliff_profile_node.py'), '--ros-args',
                            '-p', 'use_sim_time:=true', '-p', 'frame_convention:=body', '-p', 'floor_z:=-0.044',
                            '-p', 'assumed_hfov_rad:=1.15'], output='screen'),
    ])
