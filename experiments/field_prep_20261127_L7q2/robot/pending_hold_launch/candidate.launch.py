#!/usr/bin/env python3
"""
limo_integrated_auto_mapping_real.launch.py
Master Real-Robot Launch File for LIMO Pro Integrated Auto-Mapping:
Excludes all simulation components (Gazebo, GT, normalizer) and interfaces with real hardware:
1. Real LIMO base serial driver (limo_base_node on /dev/ttylimo, pub_odom_tf=false)
2. Real YDLidar driver (ydlidar_ros2_driver on /dev/ydlidar)
3. Real Orbbec DaBai driver (astra_camera dabai.launch.py)
4. URDF & robot_state_publisher
5. DaBai 3D Depth Obstacle Filter (limo_depth_obstacles)
6. State Estimator: F4 (LiDAR ICP) or F5_improved (ICP + IMU EKF)
7. Single-Authority Odom TF Relay (odom -> base_footprint, publishing /odom_nav2)
8. SLAM Toolbox Online Asynchronous Mapping (map -> odom)
9. Nav2 Navigation Stack (controller_server gated strictly to /cmd_vel_raw)
10. explore_lite Autonomous Frontier Exploration Node
11. Stall Safety Gate (/cmd_vel_raw -> /cmd_vel, depth_mode=required)
12. FAIL-SAFE MOTOR LOCK:
    - allow_motor_drive defaults to 'false'.
    - If false, /cmd_vel output is redirected to /cmd_vel_locked to prevent unexpected
      physical movement until bench testing of hardware watchdog & E-stop is completed!
"""
import os

# Config split (real vs simulation): this launch reads ONLY real-robot YAML files
#   integrated_nav2_real_depth_params.yaml, integrated_nav2_lidar_only_params.yaml, integrated_nav2_lidar_only_slow_params.yaml,
#   integrated_explore_real_params.yaml. The simulation baseline files integrated_nav2_params.yaml and integrated_explore_params.yaml
#   are NOT used here (see docs/CONFIG_SIM_VS_REAL.md).
import json

from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, GroupAction, OpaqueFunction, Shutdown
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml
from limo_capstone.c103_mapping import mapping_parameters
from limo_capstone.real_depth_profile import depth_actions, resolve_depth


DRIVER_CMD_TOPIC = '/limo_driver/cmd_vel'   # vendor driver input; written only by the Safety Gate when unlocked


def generate_launch_description():
    pkg_limo_capstone = get_package_share_directory('limo_capstone')
    pkg_limo_depth = get_package_share_directory('limo_depth_obstacles')
    pkg_limo_base = get_package_share_directory('limo_base')
    pkg_limo_desc = get_package_share_directory('limo_description')
    pkg_ydlidar = get_package_share_directory('ydlidar_ros2_driver')
    pkg_camera = get_package_share_directory('astra_camera')
    pkg_nav2 = get_package_share_directory('nav2_bringup')
    pkg_slam = get_package_share_directory('slam_toolbox')

    config_slam = os.path.join(pkg_limo_capstone, 'config', 'integrated_slam_params.yaml')
    config_nav2_depth = os.path.join(pkg_limo_capstone, 'config', 'integrated_nav2_real_depth_params.yaml')
    config_nav2_lidar = os.path.join(pkg_limo_capstone, 'config', 'integrated_nav2_lidar_only_params.yaml')
    config_nav2_lidar_slow = os.path.join(pkg_limo_capstone, 'config', 'integrated_nav2_lidar_only_slow_params.yaml')
    config_explore = os.path.join(pkg_limo_capstone, 'config', 'integrated_explore_real_params.yaml')
    config_ekf_f5 = os.path.join(pkg_limo_capstone, 'config', 'fusion_f5_improved.yaml')
    config_ekf_f1b = os.path.join(pkg_limo_capstone, 'config', 'ekf_tuned.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    estimator_type = LaunchConfiguration('estimator_type', default='f4')
    run_icp_observer = LaunchConfiguration('run_icp_observer', default='true')
    start_slam = LaunchConfiguration('start_slam', default='true')
    start_explore = LaunchConfiguration('start_explore', default='false')
    use_depth_camera = LaunchConfiguration('use_depth_camera', default='false')
    speed_profile = LaunchConfiguration('speed_profile', default='normal')
    depth_mode = LaunchConfiguration('depth_mode', default='required')
    sensor_timeout_sec = LaunchConfiguration('sensor_timeout_sec', default='0.38')
    allow_motor_drive = LaunchConfiguration('allow_motor_drive', default='false')
    drive_mode = LaunchConfiguration('drive_mode', default='diff')
    manual_probe = LaunchConfiguration('manual_mapping_probe')
    manual_input = LaunchConfiguration('manual_mapping_input')
    joy_device = LaunchConfiguration('manual_joy_device')
    joy_linear_axis = LaunchConfiguration('manual_joy_linear_axis')
    joy_turn_axis = LaunchConfiguration('manual_joy_turn_axis')
    joy_deadman = LaunchConfiguration('manual_joy_deadman')

    def validate_manual_probe(context):
        if manual_probe.perform(context) == 'false':
            return
        if (allow_motor_drive.perform(context) != 'false'
                or start_explore.perform(context) != 'false'
                or drive_mode.perform(context) != 'diff'):
            raise RuntimeError('manual_mapping_probe requires a locked base, Frontier off and diff drive')
        if manual_input.perform(context) == 'web':
            return
        if not joy_device.perform(context).strip():
            raise RuntimeError('Specify the enumerated manual_joy_device name')
        try:
            axes = [int(value.perform(context)) for value in (joy_linear_axis, joy_turn_axis, joy_deadman)]
        except ValueError as exc:
            raise RuntimeError('Supply the two observed axes and deadman button indices') from exc
        if min(axes) < 0 or axes[0] == axes[1]:
            raise RuntimeError('Supply distinct nonnegative axes and a nonnegative deadman index')

    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false')
    declare_estimator_type = DeclareLaunchArgument(
        'estimator_type', default_value='f4',
        choices=['b0', 'f1b', 'f3b', 'f4', 'f5_improved'],
        description='Selected state estimator: b0 (Wheel Odom), f1b (Tuned EKF), f3b (Comp+SlipGate), f4 (LiDAR ICP), or f5_improved (ICP+IMU EKF)'
    )
    declare_run_icp_observer = DeclareLaunchArgument(
        'run_icp_observer', default_value='true',
        description='Run F4 LiDAR ICP as background observer for stall detection/diagnostic comparison in B0/F1b/F3b modes'
    )
    declare_start_slam = DeclareLaunchArgument(
        'start_slam', default_value='true', choices=['true', 'false'],
        description='Start slam_toolbox in this launch (set false when Web MappingWorker owns SLAM/Frontier)'
    )
    declare_start_explore = DeclareLaunchArgument(
        'start_explore', default_value='false',
        description='Start explore_lite frontier exploration (disabled by default for initial test)'
    )
    declare_use_depth_camera = DeclareLaunchArgument(
        'use_depth_camera', default_value='false',
        description='Whether to enable Orbbec DaBai camera driver, TF, depth filter, and costmap layer'
    )
    declare_depth_mode = DeclareLaunchArgument(
        'depth_mode', default_value='required',
        description='Depth camera fail-safe mode for stall detector: required, optional, disabled'
    )
    declare_sensor_timeout = DeclareLaunchArgument('sensor_timeout_sec', default_value='0.38')
    declare_allow_motor = DeclareLaunchArgument(
        'allow_motor_drive', default_value='false',
        description='SAFETY LOCK: Set true only after MCU watchdog & physical E-Stop bench check!'
    )
    declare_speed_profile = DeclareLaunchArgument(
        'speed_profile', default_value='normal',
        description="'normal' (current limits, desired_linear_vel 0.32 m/s) or 'slow' (first on-ground tests: "
                    "0.15 m/s, rotation <= 0.5 rad/s, hard cap in velocity_smoother). 'slow' exists for the "
                    "lidar-only configuration only: with use_depth_camera:=true the launch shuts down."
    )
    declare_drive_mode = DeclareLaunchArgument(
        'drive_mode', default_value='diff',
        description="Nav2 kinematics profile: 'diff' (4WD differential; stock BT with Spin/BackUp, "
                    "RPP rotate-to-heading) or 'ackermann' (no-reverse BT, no in-place rotation). "
                    "Must match the LIMO hardware motion_mode (/limo_status: 0 = four-wheel differential)."
    )
    declare_enable_stall_detector = DeclareLaunchArgument(
        'enable_stall_detector', default_value='true',
        description='DEPRECATED / IGNORED: the stall gate is always in the command path '
                    '(Nav2 -> /cmd_vel_raw -> stall_detector_node -> /cmd_vel or /cmd_vel_locked). '
                    'Kept only so existing command lines that pass it still work.'
    )

    # Static TF & Extrinsics Configuration Arguments
    declare_base_footprint_z = DeclareLaunchArgument(
        'base_footprint_z', default_value='0.0',
        description='Z offset between base_footprint and base_link (0.0 for physical 4WD chassis)'
    )
    declare_publish_camera_tf = DeclareLaunchArgument(
        'publish_camera_tf', default_value='true',
        description='Whether to publish static TF for DaBai depth camera'
    )
    declare_camera_parent = DeclareLaunchArgument('camera_parent_frame', default_value='base_link')
    declare_camera_optical = DeclareLaunchArgument('camera_optical_frame', default_value='camera_link',
                                                 description='Root camera frame to attach to base_link (camera_link connects to astra_camera TF tree)')
    declare_camera_x = DeclareLaunchArgument('camera_x', default_value='0.084',
                                           description='Camera X mounting offset [UNVERIFIED: CAD reference 0.084m]')
    declare_camera_y = DeclareLaunchArgument('camera_y', default_value='0.0',
                                           description='Camera Y mounting offset [UNVERIFIED: CAD reference 0.0m]')
    declare_camera_z = DeclareLaunchArgument('camera_z', default_value='0.03',
                                           description='Camera Z mounting offset [UNVERIFIED: CAD reference 0.03m]')
    declare_camera_roll = DeclareLaunchArgument('camera_roll', default_value='0.0',
                                              description='Camera Roll mounting angle [Robot FLU to camera_link FLU: 0.0 rad]')
    declare_camera_pitch = DeclareLaunchArgument('camera_pitch', default_value='0.0',
                                               description='Camera Pitch mounting angle [Robot FLU to camera_link FLU: 0.0 rad]')
    declare_camera_yaw = DeclareLaunchArgument('camera_yaw', default_value='0.0',
                                             description='Camera Yaw mounting angle [Robot FLU to camera_link FLU: 0.0 rad]')

    # Static TF: base_footprint (Parent) -> base_link (Child)
    base_footprint_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_footprint_to_base_link',
        output='screen',
        arguments=[
            '--x', '0', '--y', '0', '--z', LaunchConfiguration('base_footprint_z'),
            '--yaw', '0', '--pitch', '0', '--roll', '0',
            '--frame-id', 'base_footprint',
            '--child-frame-id', 'base_link'
        ]
    )

    # Static TF: base_link -> DaBai camera optical frame (Configurable Extrinsics, published only when Depth is ON)
    camera_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_camera',
        output='screen',
        arguments=[
            '--x', LaunchConfiguration('camera_x'),
            '--y', LaunchConfiguration('camera_y'),
            '--z', LaunchConfiguration('camera_z'),
            '--roll', LaunchConfiguration('camera_roll'),
            '--pitch', LaunchConfiguration('camera_pitch'),
            '--yaw', LaunchConfiguration('camera_yaw'),
            '--frame-id', LaunchConfiguration('camera_parent_frame'),
            '--child-frame-id', LaunchConfiguration('camera_optical_frame')
        ],
        condition=IfCondition(PythonExpression([
            "'", use_depth_camera, "' == 'true' and '", LaunchConfiguration('publish_camera_tf'), "' == 'true'"
        ]))
    )

    # 1. Real Robot Hardware Drivers
    # A. LIMO Base Serial Driver (pub_odom_tf=false to avoid TF clash)
    # G2 Phase A: the vendor driver subscribes to every writer of its input topic, so it must not listen on /cmd_vel at all.
    # Its input is remapped to a private topic that only the Safety Gate may write when (and only when) allow_motor_drive is exactly 'true'.
    # /cmd_vel then has no endpoint in the locked configuration (the Agent's motor-path check and the Arbiter rely on that).
    limo_base_launch = GroupAction(actions=[
        SetRemap(src='cmd_vel', dst=DRIVER_CMD_TOPIC),
        SetRemap(src='/cmd_vel', dst=DRIVER_CMD_TOPIC),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_limo_base, 'launch', 'limo_base.launch.py')),
            launch_arguments={'pub_odom_tf': 'false'}.items()
        ),
    ])

    def _make_limo_base_launch(port_name='ttylimo'):
        if port_name == 'ttylimo':
            return limo_base_launch
        return GroupAction(actions=[
            SetRemap(src='cmd_vel', dst=DRIVER_CMD_TOPIC),
            SetRemap(src='/cmd_vel', dst=DRIVER_CMD_TOPIC),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_limo_base, 'launch', 'limo_base.launch.py')),
                launch_arguments={'pub_odom_tf': 'false', 'port_name': port_name}.items()
            ),
        ])

    # B. YDLidar Driver
    ydlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ydlidar, 'launch', 'ydlidar.launch.py'))
    )

    def _make_ydlidar_launch(port_path='/dev/ydlidar'):
        if port_path == '/dev/ydlidar':
            return ydlidar_launch
        rewritten = RewrittenYaml(
            source_file=os.path.join(pkg_ydlidar, 'params', 'ydlidar.yaml'),
            param_rewrites={'port': port_path},
            convert_types=True,
        )
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_ydlidar, 'launch', 'ydlidar.launch.py')),
            launch_arguments={'params_file': rewritten}.items(),
        )

    def resolve_serial_drivers(context):
        use_res = LaunchConfiguration('use_usb_resolver').perform(context).strip().lower()
        if use_res != 'true':
            return [limo_base_launch, ydlidar_launch]

        from limo_capstone.usb_device_resolver import (
            ResolverConfig,
            resolve_with_retry,
            verify_before_start,
        )

        timeout_s = float(LaunchConfiguration('usb_resolve_timeout_sec').perform(context))
        interval_s = float(LaunchConfiguration('usb_resolve_interval_sec').perform(context))
        cfg = ResolverConfig()
        res = resolve_with_retry(cfg, timeout_s=timeout_s, interval_s=interval_s)
        if res.ok:
            res = verify_before_start(res, cfg)
        if not res.ok or res.base is None or res.lidar is None:
            return [
                LogInfo(msg=(
                    f'[USB_RESOLVER FAIL-CLOSED] refusing to start limo_base/ydlidar on unverified ports: '
                    f'errors={res.errors} details={res.details}'
                ))
            ]
        return [
            LogInfo(msg=(
                f'[USB_RESOLVER OK] base={res.base.preferred_path} (port_name={res.base.port_name}, '
                f'real={res.base.real_path}, src={res.base.source}) | '
                f'lidar={res.lidar.preferred_path} (real={res.lidar.real_path}, src={res.lidar.source})'
            )),
            _make_limo_base_launch(res.base.port_name),
            _make_ydlidar_launch(res.lidar.preferred_path),
        ]

    # C. Resolve the same camera and filter dictionaries used by the no-hardware plan.
    depth_plan_only = LaunchConfiguration('depth_plan_only', default='false')
    c103_mapping = LaunchConfiguration('c103_mapping_profile')
    obstacle_memory = LaunchConfiguration('use_obstacle_memory')

    def validate_depth_trial(context):
        mode = LaunchConfiguration('depth_filter_mode').perform(context)
        timeout = LaunchConfiguration('depth_data_timeout_sec').perform(context)
        if (depth_plan_only.perform(context) == 'true' or mode == 'legacy' or timeout not in ('0.75', '1.25')) and (
                allow_motor_drive.perform(context) != 'false'):
            raise RuntimeError('Plan-only, legacy filter and alternate Depth timeout require LOCKED')

    def validate_c103(context):
        enabled = c103_mapping.perform(context) == 'true'
        if obstacle_memory.perform(context) == 'true' and not enabled:
            raise RuntimeError('Obstacle memory requires the C103 mapping profile')
        if not enabled:
            return
        requirements = {
            'use_depth_camera': 'true', 'depth_mode': 'required', 'depth_camera_profile': 'light_15',
            'depth_filter_mode': 'latest', 'start_slam': 'false', 'start_explore': 'false',
            'start_motion_watchdog': 'true', 'sensor_timeout_sec': '0.38', 'use_sim_time': 'false',
            'drive_mode': 'diff', 'manual_mapping_probe': 'false',
        }
        for name, expected in requirements.items():
            if LaunchConfiguration(name).perform(context) != expected:
                raise RuntimeError(f'C103 mapping requires {name}:={expected}')

    def configure_c103(context, plan_only):
        use_memory = obstacle_memory.perform(context) == 'true'
        scan_topic = '/scan_slam'
        params, evidence = mapping_parameters(
            config_nav2_depth, os.path.join(pkg_limo_capstone, 'config', 'c103_mapping_overlay.yaml'), use_memory
        )
        evidence['scan_topic'] = scan_topic
        evidence['memory_parameters'] = {'scan_topic': scan_topic, 'publish_in_base_frame': True} if use_memory else {}
        actions = [LogInfo(msg='Q13_C103_PLAN ' + json.dumps(evidence, sort_keys=True))]
        if plan_only:
            return actions
        directory = TemporaryDirectory(prefix='c103-nav2-')
        nav_path = Path(directory.name) / 'nav2.yaml'
        nav_path.write_text(yaml.safe_dump(params))
        context.launch_configurations['c103_nav2_params'] = str(nav_path)

        def clean_parameters(_context):
            directory.cleanup()

        context.register_event_handler(OnShutdown(on_shutdown=[OpaqueFunction(function=clean_parameters)]))
        actions.append(Node(package='limo_capstone', executable='scan_normalizer_node', output='screen',
                            parameters=[{'output_topic': scan_topic}]))
        if use_memory:
            actions.append(Node(package='limo_capstone', executable='obstacle_memory_node', output='screen',
                                parameters=[evidence['memory_parameters']]))
        return actions

    def configure_depth(context):
        profile = LaunchConfiguration('depth_camera_profile').perform(context)
        mode = LaunchConfiguration('depth_filter_mode').perform(context)
        timeout = LaunchConfiguration('depth_data_timeout_sec').perform(context)
        motor = allow_motor_drive.perform(context)
        plan_only = depth_plan_only.perform(context) == 'true'
        enabled = use_depth_camera.perform(context) == 'true'
        plan = resolve_depth(
            os.path.join(pkg_camera, 'params', 'dabai_params.yaml'),
            os.path.join(pkg_limo_capstone, 'config', 'depth_camera_real_profiles.yaml'),
            profile, mode, timeout, use_sim_time.perform(context) == 'true',
        ) if enabled else {}
        plan.update({
            'use_depth_camera': enabled,
            'allow_motor_drive': motor,
            'gate': {
                'sensor_timeout_sec': float(sensor_timeout_sec.perform(context)),
                'require_operator_unlatch': gate_reset_required,
                'reset_gating': gate_reset_required,
                'depth_mode': depth_mode.perform(context) if enabled else 'disabled',
                'command_output': DRIVER_CMD_TOPIC if motor == 'true' else '/cmd_vel_locked',
            },
            'camera_mount': {name: LaunchConfiguration(name).perform(context) for name in
                             ('publish_camera_tf', 'camera_parent_frame', 'camera_optical_frame',
                              'camera_x', 'camera_y', 'camera_z', 'camera_roll', 'camera_pitch', 'camera_yaw')},
            'watchdog': {
                'started': LaunchConfiguration('start_motion_watchdog').perform(context) == 'true',
                'enforce_gate_health': watchdog_gate_health,
            },
        })
        if enabled:
            from limo_depth_obstacles.depth_obstacle_filter_node import TF_WAIT_SEC
            plan['tf_retry'] = {'exact_capture_stamp': True, 'max_wait_s': TF_WAIT_SEC}
        actions = [LogInfo(msg='Q13_DEPTH_PLAN ' + json.dumps(plan, sort_keys=True))]
        if enabled and not plan_only:
            actions.extend(depth_actions(plan))
        if c103_mapping.perform(context) == 'true':
            actions.extend(configure_c103(context, plan_only))
        return actions

    load_urdf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_limo_desc, 'launch', 'load_urdf.launch.py'))
    )

    # 3. State Estimators: B0, F1b, F3b, F4, F5_improved
    is_b0 = PythonExpression(["'", estimator_type, "' == 'b0'"])
    is_f1b = PythonExpression(["'", estimator_type, "' == 'f1b'"])
    is_f3b = PythonExpression(["'", estimator_type, "' == 'f3b'"])
    is_f4 = PythonExpression(["'", estimator_type, "' == 'f4'"])
    is_f5 = PythonExpression(["'", estimator_type, "' == 'f5_improved'"])
    run_f4 = PythonExpression([
        "'", estimator_type, "' in ['f4', 'f5_improved'] or '", run_icp_observer, "' == 'true'"
    ])

    # F1b: Tuned 2D EKF (Wheel linear velocity + IMU yaw/wz)
    f1b_ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_f1b_node',
        output='screen',
        parameters=[config_ekf_f1b, {'use_sim_time': use_sim_time}],
        remappings=[('odometry/filtered', '/odometry/ekf_tuned')],
        condition=IfCondition(is_f1b)
    )

    # F3b: Complementary Filter + Physics-Informed Slip/Stall Gate
    comp_filter_node = Node(
        package='limo_capstone',
        executable='complementary_filter_node',
        name='complementary_filter_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(is_f3b)
    )

    # F4: 2D LiDAR Scan-Matching Odometry (ICP)
    # Launched when selected as estimator OR as diagnostic observer for B0/F1b/F3b
    f4_node = Node(
        package='limo_capstone',
        executable='lidar_scan_matcher_odom_node',
        name='lidar_scan_matcher_odom_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(run_f4)
    )

    # F5_improved: Composite Sensor Fusion (F4 ICP Pose/Vel + IMU wz)
    f5_ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_f5_improved_node',
        output='screen',
        parameters=[config_ekf_f5, {'use_sim_time': use_sim_time}],
        remappings=[('odometry/filtered', '/odometry/f5_improved')],
        condition=IfCondition(is_f5)
    )

    # 4. Single-Authority Odom TF Relay
    # Subscribes to the active estimator topic, publishes odom -> base_footprint on /tf,
    # and republishes /odom_nav2 for Nav2 stack. Exactly ONE relay is active.
    relay_b0 = Node(
        package='limo_capstone',
        executable='odom_tf_relay_node',
        name='odom_tf_relay_node',
        output='screen',
        parameters=[{
            'active_odom_topic': '/odom',
            'nav2_odom_topic': '/odom_nav2',
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'use_sim_time': use_sim_time
        }],
        condition=IfCondition(is_b0)
    )

    relay_f1b = Node(
        package='limo_capstone',
        executable='odom_tf_relay_node',
        name='odom_tf_relay_node',
        output='screen',
        parameters=[{
            'active_odom_topic': '/odometry/ekf_tuned',
            'nav2_odom_topic': '/odom_nav2',
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'use_sim_time': use_sim_time
        }],
        condition=IfCondition(is_f1b)
    )

    relay_f3b = Node(
        package='limo_capstone',
        executable='odom_tf_relay_node',
        name='odom_tf_relay_node',
        output='screen',
        parameters=[{
            'active_odom_topic': '/odometry/comp_slip_gate',
            'nav2_odom_topic': '/odom_nav2',
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'use_sim_time': use_sim_time
        }],
        condition=IfCondition(is_f3b)
    )

    relay_f4 = Node(
        package='limo_capstone',
        executable='odom_tf_relay_node',
        name='odom_tf_relay_node',
        output='screen',
        parameters=[{
            'active_odom_topic': '/odometry/lidar_odom',
            'nav2_odom_topic': '/odom_nav2',
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'use_sim_time': use_sim_time
        }],
        condition=IfCondition(is_f4)
    )

    relay_f5 = Node(
        package='limo_capstone',
        executable='odom_tf_relay_node',
        name='odom_tf_relay_node',
        output='screen',
        parameters=[{
            'active_odom_topic': '/odometry/f5_improved',
            'nav2_odom_topic': '/odom_nav2',
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'use_sim_time': use_sim_time
        }],
        condition=IfCondition(is_f5)
    )

    # 5. SLAM Toolbox (Real Clock)
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_slam, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': config_slam
        }.items(),
        condition=IfCondition(start_slam)
    )
    bad_slam_explore = Shutdown(
        reason="start_explore:=true requires start_slam:=true (keep both false when Web MappingWorker owns SLAM)",
        condition=IfCondition(PythonExpression([
            "'", start_explore, "' == 'true' and '", start_slam, "' != 'true'"
        ]))
    )

    # 6. Nav2 Navigation Stack
    enable_stall_detector = LaunchConfiguration('enable_stall_detector')
    selected_nav2_params = PythonExpression([
        "'", config_nav2_depth, "' if '", use_depth_camera, "' == 'true' else ('", config_nav2_lidar_slow,
        "' if '", speed_profile, "' == 'slow' else '", config_nav2_lidar, "')"
    ])
    # Fail closed: never run a "slow" request on a configuration that has no slow profile.
    bad_speed_profile = Shutdown(
        reason="speed_profile must be 'normal' or 'slow', and 'slow' needs use_depth_camera:=false",
        condition=IfCondition(PythonExpression([
            "('", speed_profile, "' not in ['normal', 'slow']) or ('", speed_profile, "' == 'slow' and '",
            use_depth_camera, "' == 'true')"
        ]))
    )

    # Command routing (fail-closed, no bypass):
    # G2: every Nav2 velocity command goes to /fleet/nav_cmd_vel (motion watchdog input); the watchdog alone writes /cmd_vel_raw. The stall gate is the only node
    # that publishes the final command: /cmd_vel (motor driver) when allow_motor_drive == 'true',
    # otherwise /cmd_vel_locked. enable_stall_detector is deprecated and has no effect.
    #   controller_server -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed -> /fleet/nav_cmd_vel
    #   behavior_server (spin/backup/drive_on_heading)       cmd_vel          -> /fleet/nav_cmd_vel
    # Do NOT add a global SetRemap('cmd_vel'): it is applied before node-level remaps and would
    # make velocity_smoother consume its own output (self-input loop) and publish straight to /cmd_vel.
    ackermann_bt = os.path.join(pkg_limo_capstone, 'config', 'navigate_to_pose_ackermann_no_reverse.xml')
    stock_bt = '/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml'
    nav2_params_file = RewrittenYaml(
        source_file=LaunchConfiguration('c103_nav2_params', default=selected_nav2_params),
        param_rewrites={
            'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml': PythonExpression([
                "'", ackermann_bt, "' if '", drive_mode, "' == 'ackermann' else '", stock_bt, "'"]),
            'controller_server.ros__parameters.FollowPath.use_rotate_to_heading': PythonExpression([
                "'false' if '", drive_mode, "' == 'ackermann' else 'true'"]),
        },
        convert_types=True,
    )

    nav2_output = PythonExpression([
        "'/nav2_cmd_vel_quarantined' if '", manual_probe, "' == 'true' else '/fleet/nav_cmd_vel'"
    ])
    # Behaviors (spin / backup) must enter the velocity smoother like the controller output; a second writer on the watchdog input
    # would be VELOCITY_INPUT_NOT_EXCLUSIVE (the watchdog accepts exactly one publisher from its allow-list).
    behavior_output = PythonExpression([
        "'/nav2_cmd_vel_quarantined' if '", manual_probe, "' == 'true' else '/cmd_vel_nav'"
    ])
    nav2_launch = GroupAction(
        actions=[
            SetRemap(src='cmd_vel_smoothed', dst=nav2_output),
            SetRemap(src='behavior_server:cmd_vel', dst=behavior_output),
            SetRemap(src='odom', dst='/odom_nav2'),
            SetRemap(src='/odom', dst='/odom_nav2'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_nav2, 'launch', 'navigation_launch.py')),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'params_file': nav2_params_file,
                    'autostart': 'true'
                }.items()
            )
        ]
    )
    manual_joy = GroupAction(
        condition=IfCondition(PythonExpression([
            "'", manual_probe, "' == 'true' and '", manual_input, "' == 'onboard'"
        ])),
        actions=[
            Node(package='joy', executable='joy_node', name='manual_mapping_joy',
                 parameters=[{'device_name': ParameterValue(joy_device, value_type=str),
                              'autorepeat_rate': 20.0, 'sticky_buttons': False}],
                 remappings=[('joy', '/manual_mapping/joy')]),
            Node(package='teleop_twist_joy', executable='teleop_node', name='manual_mapping_teleop',
                 parameters=[{'require_enable_button': True, 'enable_turbo_button': -1,
                              'enable_button': ParameterValue(joy_deadman, value_type=int),
                              'axis_linear.x': ParameterValue(joy_linear_axis, value_type=int),
                              'axis_angular.yaw': ParameterValue(joy_turn_axis, value_type=int),
                              'scale_linear.x': 0.10, 'scale_angular.yaw': 0.30}],
                 remappings=[('joy', '/manual_mapping/joy'), ('cmd_vel', '/fleet/manual_cmd_vel')]),
        ],
    )

    # 7. explore_lite Frontier Exploration
    explore_node = Node(
        package='explore_lite',
        executable='explore',
        name='explore_node',
        output='screen',
        parameters=[config_explore, {'use_sim_time': use_sim_time}],
        condition=IfCondition(start_explore)
    )

    # 8. Stall Safety Gate with Fail-Closed Motor Lock
    effective_depth_mode = PythonExpression([
        "'disabled' if '", use_depth_camera, "' != 'true' else '", depth_mode, "'"
    ])
    effective_require_lidar = PythonExpression([
        "'true' if ('", run_icp_observer, "' == 'true' or '", estimator_type, "' in ['f4', 'f5_improved']) else 'false'"
    ])

    gate_reset_required = True
    watchdog_gate_health = True

    # Single stall gate: /cmd_vel_raw -> (/cmd_vel | /cmd_vel_locked). Exactly one instance always runs.
    # Output topic is fail-closed: only the exact string 'true' reaches the motor driver topic.
    gate_out_topic = PythonExpression([
        "'/limo_driver/cmd_vel' if '", allow_motor_drive, "' == 'true' else '/cmd_vel_locked'"
    ])
    stall_gate = Node(
        package='limo_capstone',
        executable='stall_detector_node',
        name='stall_detector_node',
        output='screen',
        parameters=[{
            'enabled': True,
            'enable_auto_reverse': False,
            'enable_auto_rotate_recovery': False,
            'require_operator_unlatch': gate_reset_required,
            'reset_gating': gate_reset_required,
            'stall_confirm_duration_sec': 1.5,
            'depth_mode': effective_depth_mode,
            'sensor_timeout_sec': sensor_timeout_sec,
            'require_lidar_odom': effective_require_lidar,
            'estimator_odom_topic': '/odom_nav2',
            'use_sim_time': use_sim_time,
            # G2 Phase A: only the motion watchdog may write /cmd_vel_raw (GID bound to the writer's own status); a second
            # writer, another node name, a restart or a non-finite/out-of-range command is zero output until the operator resets the Gate.
            'input_exclusive_publishers': ['fleet_motion_watchdog'],
            'input_writer_status_topic': '/fleet/motion_watchdog/status',
            'input_max_abs_linear_x': 0.20, 'input_max_abs_angular_z': 0.60,
            'exclusive_cmd_vel_topic': gate_out_topic,
        }],
        remappings=[('/cmd_vel', gate_out_topic)]
    )

    # Independent motion watchdog: the only writer of /cmd_vel_raw. Without it (or without the Agent heartbeat) the Gate input
    # is silent and the Gate outputs zero; without the Gate nothing writes the driver topic. Both absences fail closed.
    motion_watchdog = Node(
        package='limo_robot_agent', executable='motion_watchdog', name='fleet_motion_watchdog',
        output='screen', condition=IfCondition(LaunchConfiguration('start_motion_watchdog')), parameters=[{
            'use_sim_time': use_sim_time,
            # Nav2's velocity_smoother is the only writer in autonomous modes; the onboard joystick teleop exists only with manual_mapping_probe
            # (Nav2 output is then quarantined), so the allow-list never admits two writers at once.
            'input_publisher_nodes': ['fleet_robot_agent', 'velocity_smoother', 'manual_mapping_teleop'],
            # G2: the Watchdog is the speed-limit enforcement point on the real robot (static ceilings 0.10/0.30 manual, 0.15/-0.10/0.50 auto;
            # approved limits can only be lower). It needs the Agent's /fleet/speed_limit sync, so an Agent that does not publish it keeps the robot at zero.
            'speed_clamp': True,
            'enforce_gate_health': watchdog_gate_health,
            # G2: the Watchdog forwards only the input channel the operating mode selects (nav for MAPPING/NAVIGATION, manual for MANUAL) and
            # fails closed on a second publisher or on motion from the other channel. The Agent must run with watchdog_mode_selector:=true.
            'mode_gate': True,
            'speed_limit_state_path': '~/.config/limo_fleet/watchdog_speed_limits.json',
            # B안(2026-11-27 후보, 실차 적용 미승인): 래치 전 STALL_PENDING 을 '출력 0 보류'로 처리한다. 기본 'false' = 배포 동작.
            'pending_hold': LaunchConfiguration('watchdog_pending_hold', default='false'),
        }]
    )

    log_deprecated_stall_arg = LogInfo(
        condition=UnlessCondition(enable_stall_detector),
        msg="[DEPRECATED] enable_stall_detector:=false is ignored: the stall gate is always in the command path."
    )

    log_lock_notice = LogInfo(
        # Same test as gate_out_topic: only the exact string 'true' unlocks; anything else (false, TRUE, empty) is locked.
        condition=IfCondition(PythonExpression(["'", allow_motor_drive, "' != 'true'"])),
        msg="[SAFETY LOCK ACTIVE] Real robot motor drive is LOCKED (allow_motor_drive is not exactly 'true'). Commands redirected to /cmd_vel_locked."
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_estimator_type,
        declare_run_icp_observer,
        declare_start_slam,
        declare_start_explore,
        declare_use_depth_camera,
        declare_depth_mode,
        DeclareLaunchArgument('depth_camera_profile', default_value='q13', choices=['q13', 'light_15']),
        DeclareLaunchArgument('depth_filter_mode', default_value='latest', choices=['legacy', 'latest']),
        DeclareLaunchArgument('depth_data_timeout_sec', default_value='0.75', choices=['0.75', '1.25']),
        DeclareLaunchArgument('c103_mapping_profile', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_obstacle_memory', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('depth_plan_only', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('watchdog_pending_hold', default_value='false', choices=['true', 'false']),
        declare_sensor_timeout,
        declare_allow_motor,
        DeclareLaunchArgument('start_motion_watchdog', default_value='true', choices=['true', 'false'],
                              description='false when a supervisor service runs the Watchdog (never two Watchdogs: the Gate refuses a second writer)'),
        DeclareLaunchArgument('manual_mapping_probe', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('manual_mapping_input', default_value='onboard', choices=['onboard', 'web']),
        DeclareLaunchArgument('manual_joy_device', default_value=''),
        DeclareLaunchArgument('manual_joy_linear_axis', default_value='-1'),
        DeclareLaunchArgument('manual_joy_turn_axis', default_value='-1'),
        DeclareLaunchArgument('manual_joy_deadman', default_value='-1'),
        declare_speed_profile,
        declare_drive_mode,
        declare_enable_stall_detector,
        declare_base_footprint_z,
        declare_publish_camera_tf,
        declare_camera_parent,
        declare_camera_optical,
        declare_camera_x,
        declare_camera_y,
        declare_camera_z,
        declare_camera_roll,
        declare_camera_pitch,
        declare_camera_yaw,
        DeclareLaunchArgument('use_usb_resolver', default_value='true', choices=['true', 'false'],
                              description='Fail-closed USB topology resolver for limo_base and ydlidar serial ports'),
        DeclareLaunchArgument('usb_resolve_timeout_sec', default_value='5.0',
                              description='Bounded max wait seconds for delayed USB serial enumeration'),
        DeclareLaunchArgument('usb_resolve_interval_sec', default_value='0.5',
                              description='Polling interval seconds during bounded USB serial resolution'),
        OpaqueFunction(function=validate_depth_trial),
        OpaqueFunction(function=validate_c103),
        OpaqueFunction(function=configure_depth, condition=IfCondition(depth_plan_only)),
        GroupAction(condition=UnlessCondition(depth_plan_only), actions=[
            bad_slam_explore,
            log_lock_notice,
            OpaqueFunction(function=validate_manual_probe),
            bad_speed_profile,
            log_deprecated_stall_arg,
        ]),
        OpaqueFunction(function=resolve_serial_drivers, condition=UnlessCondition(depth_plan_only)),
        OpaqueFunction(function=configure_depth, condition=UnlessCondition(depth_plan_only)),
        GroupAction(condition=UnlessCondition(depth_plan_only), actions=[
            load_urdf_launch,
            base_footprint_tf,
            camera_tf_node,
            f1b_ekf_node,
            comp_filter_node,
            f4_node,
            f5_ekf_node,
            relay_b0,
            relay_f1b,
            relay_f3b,
            relay_f4,
            relay_f5,
            slam_launch,
            nav2_launch,
            manual_joy,
            explore_node,
            motion_watchdog,
            stall_gate
        ])
    ])
