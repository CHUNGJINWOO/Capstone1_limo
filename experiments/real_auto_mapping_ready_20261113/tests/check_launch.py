"""Evaluate the pinned real launch without starting any action/process/device."""
import importlib.util
from pathlib import Path
import sys
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.utilities import perform_substitutions, normalize_to_list_of_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

root=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('ready_real',root/'reference/real_mapping_20261112.launch.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
entities=module.generate_launch_description().entities
def value(c,x):return perform_substitutions(c,normalize_to_list_of_substitutions(x))
def context(**kwargs):
    c=LaunchContext()
    for entity in entities:
        if isinstance(entity,DeclareLaunchArgument):
            c.launch_configurations[entity.name]=value(c,entity.default_value)
    c.launch_configurations.update(kwargs)
    return c
checks=[]
def check(name,ok):
    checks.append(bool(ok));print(('PASS ' if ok else 'FAIL ')+name)
for estimator in ['b0','f4','f5_improved']:
    c=context(estimator_type=estimator,scan_normalizer='true',use_depth_camera='true',use_sim_time='false')
    active=[e for e in entities if isinstance(e,Node) and (e.condition is None or e.condition.evaluate(c))]
    exe=lambda node:value(c,node.node_executable)
    gates=[e for e in active if exe(e)=='stall_detector_node']
    check(estimator+': exactly one unchanged Gate and one odom relay',len(gates)==1 and sum(exe(e)=='odom_tf_relay_node' for e in active)==1)
    gate=gates[0]
    check(estimator+': default motor output LOCKED',[(value(c,a),value(c,b)) for a,b in gate._Node__remappings]==[('/cmd_vel','/cmd_vel_locked')])
    params=evaluate_parameters(c,gate._Node__parameters)[0]
    check(estimator+': Gate enabled/required depth, no reverse/reset policy changes',params['enabled'] is True and params['depth_mode']=='required' and params['sensor_timeout_sec']==.38 and params['enable_auto_reverse'] is False)
    check(estimator+': one scan normalizer',sum(exe(e)=='scan_normalizer_node' for e in active)==1)
    check(estimator+': Frontier stays off',not any(exe(e)=='explore' for e in active))
    check(estimator+': no simulated data producers',not any(exe(e) in ['sensor_normalizer_node','ground_truth_publisher_node','depth_to_pointcloud_fixed_node'] for e in active))
    for e in entities:
        if not isinstance(e,IncludeLaunchDescription):continue
        source=e.launch_description_source
        source.get_launch_description(c)
        if Path(source.location).name!='online_async_launch.py':continue
        args=dict(e.launch_arguments)
        path=value(c,args['slam_params_file'])
        check(estimator+': SLAM alone consumes /scan_slam',yaml.safe_load(Path(path).read_text())['slam_toolbox']['ros__parameters']['scan_topic']=='/scan_slam')
check('no Gazebo ExecuteProcess in real launch',not any(isinstance(e,ExecuteProcess) and not isinstance(e,Node) for e in entities))
print(f'{sum(checks)}/{len(checks)} PASS (static only)')
sys.exit(0 if all(checks) else 1)
