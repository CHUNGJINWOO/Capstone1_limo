"""Resolve the real-camera profile once for planning and launching."""
import hashlib
from pathlib import Path

import yaml
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def load_parameters(path):
    data = Path(path).read_bytes()
    params = yaml.safe_load(data)
    if not isinstance(params, dict):
        raise ValueError(f'expected a YAML mapping: {path}')
    return params, hashlib.sha256(data).hexdigest()


def resolve_depth(camera_file, profiles_file, profile_name, filter_mode, timeout, use_sim_time):
    vendor, vendor_sha = load_parameters(camera_file)
    profiles, profiles_sha = load_parameters(profiles_file)
    selected = profiles[profile_name]
    return {
        'camera_profile': profile_name,
        'camera': {**vendor, **selected['camera_overrides']},
        'components': {
            'camera': 'astra_camera::OBCameraNodeFactory',
            'point_cloud_xyz': 'astra_camera::PointCloudXyzNode',
            **({'point_cloud_xyzrgb': 'astra_camera::PointCloudXyzrgbNode'} if selected['rgb_point_cloud'] else {}),
        },
        'filter_mode': filter_mode,
        'filter': {
            'use_sim_time': use_sim_time,
            'height_frame': 'base_footprint',
            'input_topic': '/camera/depth/points',
            'processing_hz': 4.0,
            'point_stride': 4,
            'data_timeout_sec': float(timeout),
            'latest_frame_policy': filter_mode == 'latest',
        },
        'inputs_sha256': {'vendor_camera_yaml': vendor_sha, 'camera_profiles_yaml': profiles_sha},
    }


def depth_actions(plan):
    components = [
        ComposableNode(package='astra_camera', plugin=plugin, name=name, namespace='camera',
                       parameters=[plan['camera']] if name == 'camera' else [])
        for name, plugin in plan['components'].items()
    ]
    return [
        ComposableNodeContainer(name='astra_camera_container', namespace='', package='rclcpp_components',
                                executable='component_container', composable_node_descriptions=components,
                                output='screen'),
        Node(package='limo_depth_obstacles', executable='depth_obstacle_filter_node',
             name='depth_obstacle_filter', output='screen', parameters=[plan['filter']]),
    ]
