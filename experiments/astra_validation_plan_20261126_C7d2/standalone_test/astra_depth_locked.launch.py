"""Astra 단독 Depth 잠금 시험. Base와 속도 명령 경로를 생성하지 않는다."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from limo_capstone.real_depth_profile import resolve_depth


def generate_launch_description():
    plan = resolve_depth(
        get_package_share_directory('astra_camera') + '/params/dabai_params.yaml',
        '/home/ROBOT_USER/astra_candidate_Q8v3_20261126/profile_candidate/profiles_candidate_NOT_DEPLOYED.yaml',
        'light_15', 'latest', '1.25', False,
    )
    components = [ComposableNode(package='astra_camera', plugin=plugin, name=name,
                                namespace='camera', parameters=[plan['camera']] if name == 'camera' else [])
                  for name, plugin in plan['components'].items()]
    return LaunchDescription([ComposableNodeContainer(
        name='astra_depth_locked_container', namespace='', package='rclcpp_components',
        executable='component_container', composable_node_descriptions=components, output='screen')])
