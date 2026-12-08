#!/usr/bin/env python3
"""Generate office_limo.launch.py from the existing LIMO Gazebo launch (capstone_ws, read only). Changes (each replacement must match exactly once):
 world -> ./office_limo.world (world name sim_world), resource/plugin paths for the Office models and rmf plugins, lounge-only overhead camera bridge removed,
 Nav2 outputs -> /cmd_vel_pre_cm, Collision Monitor C (monitor + obstacle_memory_node) in front of the UNCHANGED Safety Gate (stall_detector_node -> /cmd_vel)."""
import os
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
SRC = os.path.join(ROOT, 'capstone_ws/install/limo_capstone/share/limo_capstone/launch/limo_integrated_auto_mapping_sim_diff.launch.py')
s = open(SRC).read()
def rep(old, new, count=1):
    global s
    assert s.count(old) == count, f'expected {count} match(es) of {old[:70]!r}, found {s.count(old)}'
    s = s.replace(old, new)
rep("default_world = os.path.join(pkg_limo_capstone, 'worlds', 'lounge_evaluation_world.sdf')", f"default_world = '{os.path.join(HERE, 'office_limo.world')}'")
rep("'-world', 'lounge_world',", "'-world', 'sim_world',")
rep("            '/lounge/overhead@sensor_msgs/msg/Image[ignition.msgs.Image',\n", "")
rep("/world/lounge_world/dynamic_pose/info", "/world/sim_world/dynamic_pose/info", 2)
H = os.path.expanduser('~/rmf_demos_humble')
rep('resource_path = f"{models_dir}:{mesh_dir}:{os.path.dirname(default_world)}"',
    f'resource_path = f"{{models_dir}}:{{mesh_dir}}:{{os.path.dirname(default_world)}}:{H}/models:{H}/ws/install/rmf_demos_assets/share/rmf_demos_assets/models:{H}/ws/install/rmf_demos_maps/share/rmf_demos_maps/maps/office/models"')
rep("    set_gz_res = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path)\n", "    set_gz_res = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path)\n" +
    f"    set_plug = SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '{H}/prefix/opt/ros/humble/lib/rmf_robot_sim_gz_plugins:{H}/prefix/opt/ros/humble/lib/rmf_building_sim_gz_plugins')\n") if False else None
rep("    set_gz_res = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path)\n",
    "    set_gz_res = SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path)\n"
    f"    set_plug = SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '{H}/prefix/opt/ros/humble/lib/rmf_robot_sim_gz_plugins:{H}/prefix/opt/ros/humble/lib/rmf_building_sim_gz_plugins')\n")
rep("        set_gz_res,\n        rsp_node,", "        set_gz_res,\n        set_plug,\n        rsp_node,")
rep("SetRemap(src='cmd_vel_smoothed', dst='/cmd_vel_raw'),", "SetRemap(src='cmd_vel_smoothed', dst='/cmd_vel_pre_cm'),")
rep("SetRemap(src='behavior_server:cmd_vel', dst='/cmd_vel_raw'),", "SetRemap(src='behavior_server:cmd_vel', dst='/cmd_vel_pre_cm'),")
rep("from launch.actions import ", "from launch.actions import OpaqueFunction, ")
CM = '''    # ---- Collision Monitor C (EXPERIMENTAL): Nav2 -> /cmd_vel_pre_cm -> monitor -> /cmd_vel_raw -> unchanged Gate -> /cmd_vel
    def _cm(context, *a, **k):
        import yaml
        cfg = os.path.join(get_package_share_directory('limo_collision_guard'), 'config', 'collision_monitor_limo.yaml')
        params = yaml.safe_load(open(cfg))['collision_monitor']['ros__parameters']
        params['use_sim_time'] = True; params['scan']['topic'] = '/scan'; params['observation_sources'] = ['scan', 'depth', 'memory']
        return [Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor', output='screen', parameters=[params]),
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='collision_monitor_manager', output='screen',
                     parameters=[{'autostart': True, 'node_names': ['collision_monitor'], 'use_sim_time': True, 'bond_timeout': 4.0}]),
                Node(package='limo_collision_guard', executable='obstacle_memory_node', name='obstacle_memory', output='screen',
                     parameters=[{'use_sim_time': True, 'scan_topic': '/scan', 'base_frame': 'base_footprint'}])]
    cm_action = OpaqueFunction(function=_cm)

'''
rep("    # 10. Optional Video Recorder\n", CM + "    # 10. Optional Video Recorder\n")
rep("        stall_gate_node,\n        recorder_node\n    ])", "        stall_gate_node,\n        cm_action,\n        recorder_node\n    ])")
rep("    return LaunchDescription([", "    return LaunchDescription([") 
open(os.path.join(HERE, 'office_limo.launch.py'), 'w').write(s)
print('office_limo.launch.py written')
