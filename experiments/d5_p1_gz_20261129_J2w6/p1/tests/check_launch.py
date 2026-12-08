"""ROS 프로세스를 실행하지 않고 실제 LaunchDescription의 선택을 검사한다."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from unittest.mock import patch
import os
import sys

from launch import LaunchContext
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

root = Path(__file__).resolve().parents[1]
repo = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]).resolve()


def load(name, path):
    spec = spec_from_file_location(name, path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


edge = load('edge', root / 'candidate/secstab/tests/gazebo/edge_gazebo_secwd.launch.py')
local = load('central', root / 'candidate/secstab/candidate/launch/d5_central.launch.py')
local.CAND = repo / 'experiments/d5_secstab_20261128_J6r3/candidate'
profiles = load('profiles', root / 'candidate/localization/profiles.py')
for case in 'ABCD':
    env = profiles.environment(case, 'o6')
    env.update(ROS_LOCALHOST_ONLY='1', IGN_PARTITION='p1-static-test', ROS_DOMAIN_ID='191',
               ROS_SECURITY_ENABLE='true', ROS_SECURITY_STRATEGY='Enforce',
               DIST_WS=str(repo.parent / 'Capstone1_limo_distributed_20261126/capstone_ws'))
    with patch.dict(os.environ, env):
        actions = edge.generate_launch_description().entities
    assert isinstance(actions[1], ExecuteProcess if case in 'BD' else Node)
    assert isinstance(actions[2], Node)
    print(case, env['D5_ESTIMATOR'], env['D5_AMCL_PARAMS'])

out.mkdir(exist_ok=False)
ctx = LaunchContext()
ctx.launch_configurations.update(dict(
    mode='gazebo_distributed', capstone_config=str(repo / 'capstone_ws/src/limo_capstone/config'),
    run_dir=str(out), ipc='unused', nav_profile='base', scan_core='', tf_audit_executable='',
    depth='false', decoder_executable='', map_yaml='', amcl_params='', plan_only='false',
    supervision='false', map_id='', map_version='', require_safety_status='true', nav2='false', explore='true'))
with patch.dict(os.environ, {'D5_P1_FRONTIER_EXECUTABLE': str(root / 'results/frontier-build-03/explore')}):
    actions = local.setup(ctx)
assert isinstance(actions[-1], ExecuteProcess)
argv = [''.join(token.perform(ctx) for token in entry) for entry in actions[-1].process_description.cmd]
assert 'serialize_frontier_goals:=true' in argv and 'start_paused:=true' in argv
assert sum('/d5/gate/frontier/navigate_to_pose/_action/' in arg for arg in argv) == 5
print('PASS: 4 Edge profiles and Central Frontier launch selection without process launch')
