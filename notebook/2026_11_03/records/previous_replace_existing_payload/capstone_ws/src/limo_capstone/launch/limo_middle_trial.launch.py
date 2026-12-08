"""기존 explore_lite에 middle 수정본을 반영한 뒤 실행하는 탐색 launch."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('limo_capstone'))
    # 원래 패키지를 그대로 사용한다. LIMO_COPY의 explore.cpp 교체와 재빌드가 선행되어야 한다.
    # 이 명령은 목표를 자동 전송하므로 SLAM·Nav2·TF를 확인한 뒤 실행한다.
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='explore_lite', executable='explore', name='explore_node', output='screen',
             parameters=[str(share/'config/explore.yaml'),
                         {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                        value_type=bool)}])])
