"""PREPARED, NOT EXECUTED ON THE REAL ROBOT. Localization-only variation of the real bundle's launch: same hardware/odom/Nav2/Safety Gate,
but SLAM Toolbox (online_async_launch.py) is REMOVED and replaced by AMCL on the SAVED map_002 (static map), so that map -> odom comes from
AMCL in the frame of map_002 and the RMF graph is valid. Same loading technique as fleet_control/gazebo/localized_sim.launch.py (reference
launch is loaded and filtered, never edited).

Safety defaults forced here: start_explore=false, allow_motor_drive=false, scan_normalizer=true (AMCL and the supervisor use /scan_slam).
Exactly one map->odom authority: asserts that exactly ONE slam include and ONE explore node were removed, else refuses to start.

  ros2 launch real_localized_map002.launch.py map_yaml:=/path/map_002.yaml pgm_sha256:=<hex> content_sha256:=<hex> initial_x:=0.0 initial_y:=0.0 initial_yaw:=0.0
Environment: LIMO_REAL_LAUNCH=<path to limo_integrated_auto_mapping_real.launch.py> (default: the installed limo_capstone package)."""
import importlib.util
import os
import sys

import yaml
import ament_index_python.packages as _aip
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
FORCED_DEFAULTS = {'start_explore': 'false', 'allow_motor_drive': 'false', 'scan_normalizer': 'true'}


def _reference():
    path = os.environ.get('LIMO_REAL_LAUNCH') or os.path.join(_aip.get_package_share_directory('limo_capstone'), 'launch', 'limo_integrated_auto_mapping_real.launch.py')
    spec = importlib.util.spec_from_file_location('reference_real_mapping', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module.generate_launch_description()


def _source_path(src):
    """file path of an include WITHOUT loading it (loading needs every included package to be installed). Humble keeps the literal
    path in a private attribute (the public `location` is only a repr before the file is loaded); falls back to loading."""
    raw = getattr(src, '_LaunchDescriptionSource__location', None)
    items = raw if isinstance(raw, (list, tuple)) else [raw]
    if raw is not None and all(hasattr(x, 'text') for x in items):
        return ''.join(x.text for x in items)
    src.get_launch_description(LaunchContext())
    return src.location


def filter_reference(entities):
    """returns (kept_entities, removed_slam_count, removed_explore_count)"""
    kept, slam, explore = [], 0, 0
    for e in entities:
        if isinstance(e, IncludeLaunchDescription):
            if os.path.basename(_source_path(e.launch_description_source)) == 'online_async_launch.py':
                slam += 1; continue
        if isinstance(e, Node) and e.node_executable == 'explore':
            explore += 1; continue
        if isinstance(e, DeclareLaunchArgument) and e.name in FORCED_DEFAULTS:
            e = DeclareLaunchArgument(e.name, default_value=FORCED_DEFAULTS[e.name])
        kept.append(e)
    return kept, slam, explore


def _amcl_node(context, *a, **k):
    with open(os.path.join(HERE, 'amcl_real_map002.yaml')) as f:
        params = yaml.safe_load(f)['amcl']['ros__parameters']
    params['initial_pose'] = {'x': float(LaunchConfiguration('initial_x').perform(context)), 'y': float(LaunchConfiguration('initial_y').perform(context)),
                              'z': 0.0, 'yaw': float(LaunchConfiguration('initial_yaw').perform(context))}
    return [Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=[params]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='localization_manager', output='screen',
                 parameters=[{'autostart': True, 'node_names': ['amcl'], 'use_sim_time': False}])]


def generate_launch_description():
    kept, slam, explore = filter_reference(_reference().entities)
    assert slam == 1, 'Reference launch changed: expected exactly one SLAM Toolbox include; refusing to start (would create two map->odom authorities)'
    assert explore <= 1
    pgm_sha, content_sha = LaunchConfiguration('pgm_sha256'), LaunchConfiguration('content_sha256')
    extra = [
        DeclareLaunchArgument('map_yaml', description='SAVED map_002.yaml (its PGM is hash-checked by static_map_publisher)'),
        DeclareLaunchArgument('pgm_sha256'), DeclareLaunchArgument('content_sha256'),
        DeclareLaunchArgument('initial_x', default_value='0.0'), DeclareLaunchArgument('initial_y', default_value='0.0'), DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        ExecuteProcess(cmd=[sys.executable, '-u', os.path.join(HERE, 'static_map_publisher.py'), '--map-yaml', LaunchConfiguration('map_yaml'),   # single /map authority, 1 Hz
                            '--expect-pgm-sha256', pgm_sha, '--expect-content-sha256', content_sha], name='static_map_publisher', output='screen'),
        OpaqueFunction(function=_amcl_node),
    ]
    return LaunchDescription(kept + extra)
