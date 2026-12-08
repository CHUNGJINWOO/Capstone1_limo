"""[Claude-05 12-02] **모의 전용**: Gazebo(LIMO diff 모델+깊이 카메라)를 경량 launch의 센서 자리에 연결한다(준비, 실행 검증 전).
내는 것: /scan(±110°), /odom, /imu, /camera/depth/image_raw·camera_info, URDF TF, camera_link→camera_depth_optical_frame.
받는 것: /cmd_vel_locked → 0.2 s 시한 중계 → Gazebo 구동. 실차 토픽 /cmd_vel에는 닿지 않는다.
함께 띄우는 경량 launch 인자: use_sim_time:=true start_sensors:=false base_footprint_z:=0.15 camera_x:=0.12 camera_z:=0.04
camera_pitch:=0.0 camera_roll:=0.0  (모의 카메라: base_footprint 앞 0.12, 높이 0.19)
환경: ROS_LOCALHOST_ONLY=1, IGN_PARTITION(격리), D5_DEPTH=1, D5_SCAN_220=1, 선택 D5_GZ_NVIDIA=1, GZ_WORLD, GZ_SPAWN"""
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

REPO = os.path.realpath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
GZ = os.path.join(REPO, 'experiments/d7_c05_stall_restore_cliff_20261130_Q2v7/viscol_gz_20261201/tests/gazebo')


def generate_launch_description():
    assert os.environ.get('D5_DEPTH') == '1' and os.environ.get('D5_SCAN_220') == '1', 'D5_DEPTH=1, D5_SCAN_220=1 필요'
    sim = {'use_sim_time': True}
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(os.path.dirname(os.path.realpath(__file__)), 'gz_world.launch.py'))),
        ExecuteProcess(cmd=['python3', '-s', '-B', os.path.join(GZ, 'sim_depth_adapter.py'), '--ros-args', '-p', 'use_sim_time:=true'],
                       output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='sim_camera_optical_tf', parameters=[sim],
             arguments=['--roll', '-1.5707963', '--yaw', '-1.5707963', '--frame-id', 'camera_link',
                        '--child-frame-id', 'camera_depth_optical_frame']),
    ])
