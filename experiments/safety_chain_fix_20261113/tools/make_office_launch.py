#!/usr/bin/env python3
"""Generate office/office_limo_<variant>.launch.py from the existing Office+LIMO launch (experiments/office_limo_sim_20261113, READ ONLY).
Only the safety-chain processes are swapped for the node scripts of this workspace (each replacement must match exactly once):
  baseline : obstacle_memory_node + stall_detector_node of ../baseline (Gate parameters of the sim launch)
  fixed    : + fixed Gate profile, fixed F4 (diagnostics v2), BackUp-free behaviour tree
  fixed2   : fixed + memory policy v2 (points in base frame, approach footprint topic), monitor yaml v2, and a Nav2 parameter file in which the remembered
             cells are a costmap layer of their own (the planner must know what the monitor will stop for).
Gazebo world, LIMO model, sensors, SLAM, explore_lite and the Collision Monitor binary are untouched."""
import os, sys, yaml
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(HERE); EXP = os.path.dirname(WS); REPO = os.path.dirname(EXP)
SRC = os.path.join(EXP, 'office_limo_sim_20261113', 'office_limo.launch.py')
variant = sys.argv[1]; assert variant in ('baseline', 'fixed', 'fixed2', 'fixed3')
# fixed3 = fixed2 + A1 (fixed3/nodes/obstacle_memory_node.py). Every file fixed3/ does not provide is taken from fixed2/ unchanged; all fixed2 logic below applies to it.
base = 'fixed2' if variant == 'fixed3' else variant
def pick(rel):
    p = os.path.join(WS, variant, rel)
    return p if os.path.exists(p) else os.path.join(WS, base, rel)
V = os.path.join(WS, base); s = open(SRC).read(); os.makedirs(os.path.join(WS, 'office'), exist_ok=True)


def rep(old, new, count=1):
    global s
    assert s.count(old) == count, f'expected {count} match(es) of {old[:70]!r}, found {s.count(old)}'
    s = s.replace(old, new)


gate = {'enabled': True, 'enable_auto_reverse': False, 'enable_auto_rotate_recovery': False, 'require_operator_unlatch': True, 'depth_mode': 'required',
        'sensor_timeout_sec': 0.38, 'estimator_odom_topic': '/odom_nav2', 'use_sim_time': True}                      # = the sim launch (note: the REAL launch uses require_operator_unlatch False)
if base != 'baseline':
    gate.update({'scan_slam_topic': '/scan', 'memory_status_topic': '/collision_monitor/memory_status', 'check_header_stamps': True,
                 'latch_safety_faults': True, 'block_resume_of_fault_goals': True,
                 'tf_checks': ['odom,base_footprint,1.0', 'base_footprint,laser_link,0', 'base_footprint,depth_camera_link,0']})
gf = os.path.join(WS, 'office', f'gate_{variant}.params.yaml'); yaml.safe_dump({'stall_detector_node': {'ros__parameters': gate}}, open(gf, 'w'))
mem = ['-p', 'use_sim_time:=true', '-p', 'scan_topic:=/scan', '-p', 'base_frame:=base_footprint']
if base == 'fixed2':
    mem += ['-p', 'publish_in_base_frame:=true', '-p', 'approach_footprint_topic:=/collision_monitor/approach_footprint', '-p', 'depth_frame_x:=0.12']
cm_yaml = pick('config/collision_monitor_limo.yaml')
if not os.path.exists(cm_yaml): cm_yaml = os.path.join(WS, 'baseline/config/collision_monitor_limo.yaml')

rep("from launch.actions import OpaqueFunction, ", "from launch.actions import OpaqueFunction, ExecuteProcess as SafetyExec, ")
rep("        cfg = os.path.join(get_package_share_directory('limo_collision_guard'), 'config', 'collision_monitor_limo.yaml')\n", f"        cfg = '{cm_yaml}'\n")
rep("""                Node(package='limo_collision_guard', executable='obstacle_memory_node', name='obstacle_memory', output='screen',
                     parameters=[{'use_sim_time': True, 'scan_topic': '/scan', 'base_frame': 'base_footprint'}])]""",
    f"""                SafetyExec(cmd={['python3', pick('nodes/obstacle_memory_node.py'), '--ros-args'] + mem!r}, output='screen')]""")
a = s.index("    stall_gate_node = Node("); b = s.index("    # ---- Collision Monitor C")
s = s[:a] + f"    stall_gate_node = SafetyExec(cmd=['python3', '{pick('nodes/stall_detector_node.py')}', '--ros-args', '--params-file', '{gf}'], output='screen')\n\n" + s[b:]
if base != 'baseline':
    rep("""    f4_node = Node(
        package='limo_capstone',
        executable='lidar_scan_matcher_odom_node',
        name='lidar_scan_matcher_odom_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )""", f"    f4_node = SafetyExec(cmd=['python3', '{pick('nodes/lidar_scan_matcher_odom_node.py')}', '--ros-args', '-p', 'use_sim_time:=true'], output='screen')")
    # the diff Nav2 yaml has no default_nav_to_pose_bt_xml key (RewrittenYaml cannot add one): set it as a group parameter instead
    rep("            SetRemap(src='cmd_vel_smoothed', dst='/cmd_vel_pre_cm'),\n",
        f"            __import__('launch_ros.actions', fromlist=['SetParameter']).SetParameter(name='default_nav_to_pose_bt_xml', value='{pick('config/navigate_to_pose_diff_no_backup.xml')}'),\n"
        "            SetRemap(src='cmd_vel_smoothed', dst='/cmd_vel_pre_cm'),\n")
if base == 'fixed2':
    src_yaml = os.path.join(REPO, 'capstone_ws/install/limo_capstone/share/limo_capstone/config/integrated_nav2_diff_params.yaml')
    y = yaml.safe_load(open(src_yaml))
    for k in ('local_costmap', 'global_costmap'):
        p = y[k][k]['ros__parameters']      # robot_radius / inflation are NOT changed: with 0.22 / 0.40 (run office03 explore_rep1) explore_lite reported 'No frontiers found' after 26 s
        p['memory_layer'] = {'plugin': 'nav2_costmap_2d::ObstacleLayer', 'enabled': True, 'observation_sources': 'memory scan_clear',
                             # remembered cells: marking only. They are re-marked every cycle while the memory holds them.
                             'memory': {'topic': '/collision_monitor/memory_points', 'data_type': 'PointCloud2', 'marking': True, 'clearing': False,
                                        'min_obstacle_height': -0.10, 'max_obstacle_height': 0.50, 'obstacle_max_range': 2.5, 'obstacle_min_range': 0.0},
                             # LiDAR rays clear THIS layer only, so a cell the memory has released disappears from the costmap as soon as a ray crosses it
                             'scan_clear': {'topic': '/scan', 'data_type': 'LaserScan', 'marking': False, 'clearing': True, 'max_obstacle_height': 2.0,
                                            'raytrace_max_range': 4.0, 'raytrace_min_range': 0.0}}
        i = p['plugins'].index('inflation_layer'); p['plugins'] = p['plugins'][:i] + ['memory_layer'] + p['plugins'][i:]
    nf = os.path.join(WS, 'office', f'nav2_office_{variant}.yaml')
    open(nf, 'w').write('# GENERATED by tools/make_office_launch.py from capstone_ws integrated_nav2_diff_params.yaml (source file untouched).\n'
                        '# Changes: memory_layer added to both costmaps (robot_radius 0.18 and inflation_radius 0.28 unchanged).\n' + yaml.safe_dump(y, sort_keys=False))
    rep("    config_nav2 = os.path.join(pkg_limo_capstone, 'config', 'integrated_nav2_diff_params.yaml')", f"    config_nav2 = '{nf}'")
out = os.path.join(WS, 'office', f'office_limo_{variant}.launch.py'); open(out, 'w').write(s); print(out)
