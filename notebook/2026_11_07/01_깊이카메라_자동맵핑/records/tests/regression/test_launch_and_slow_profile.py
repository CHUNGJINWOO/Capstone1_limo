"""실제 launch 함수와 복사한 YAML의 선택·변경 범위를 검사한다."""
import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext

ROOT = Path(__file__).resolve().parents[3]
PACKAGE = ROOT / 'src/limo_auto_mapping'


def flatten(value, prefix=()):
    if isinstance(value, dict):
        return {key: item for name, child in value.items()
                for key, item in flatten(child, prefix + (name,)).items()}
    return {prefix: value}


def test_slow_yaml_changes_only_explicit_speed_settings():
    baseline = yaml.safe_load((ROOT / 'records/baseline/nav2_explore_params.yaml').read_text())
    slow = yaml.safe_load((PACKAGE / 'config/nav2_mapping_slow.yaml').read_text())
    before, after = flatten(baseline), flatten(slow)
    changes = {key: after[key] for key in before if before[key] != after[key]}
    dwb = ('controller_server', 'ros__parameters', 'FollowPath')
    assert changes == {
        dwb + ('max_vel_x',): .10,
        dwb + ('max_speed_xy',): .10,
        dwb + ('max_vel_theta',): .4,
        dwb + ('trans_stopped_velocity',): .02,
        ('behavior_server', 'ros__parameters', 'max_rotational_vel'): .4,
        ('behavior_server', 'ros__parameters', 'min_rotational_vel'): .1,
        ('velocity_smoother', 'ros__parameters', 'max_velocity'): [.10, 0., .4],
        ('velocity_smoother', 'ros__parameters', 'min_velocity'): [-.10, 0., -.4],
    }
    assert before.keys() == after.keys()


@pytest.fixture
def launch_module(tmp_path, monkeypatch):
    spec = importlib.util.spec_from_file_location(
        'tested_mapping_launch', PACKAGE / 'launch/auto_mapping.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    capstone = tmp_path / 'limo_capstone'
    (capstone / 'config').mkdir(parents=True)
    (capstone / 'config/slam_params.yaml').write_text('slam_toolbox:\n  ros__parameters: {}\n')
    (capstone / 'config/nav2_explore_params.yaml').write_text('{}')
    shares = {'limo_auto_mapping': PACKAGE, 'limo_capstone': capstone,
              'nav2_bringup': tmp_path / 'nav2_bringup'}
    monkeypatch.setattr(module, 'get_package_share_directory', lambda name: str(shares[name]))
    return module, capstone


def context(**kwargs):
    c = LaunchContext()
    c.launch_configurations.update({
        'nav2_profile': 'slow', 'nav2_params_file': '', 'use_sim_time': 'false',
        'posegraph': '', 'start_pose': '', 'require_localization_ready': 'false', **kwargs})
    return c


def selected_params(module, ctx):
    actions = module.start(ctx)
    assert len(actions) == 4  # 설정 경로 기록·SLAM·Nav2·Action 서버
    return dict(actions[2].launch_arguments)['params_file']


def test_launch_selects_slow_original_and_custom(launch_module, tmp_path):
    module, capstone = launch_module
    assert selected_params(module, context()) == str(PACKAGE / 'config/nav2_mapping_slow.yaml')
    assert selected_params(module, context(nav2_profile='original')) == str(
        capstone / 'config/nav2_explore_params.yaml')
    custom = tmp_path / 'custom.yaml'
    custom.write_text('{}')
    assert selected_params(module, context(nav2_params_file=str(custom))) == str(custom)


def test_launch_rejects_missing_custom_yaml(launch_module, tmp_path):
    module, _ = launch_module
    with pytest.raises(RuntimeError, match='parameter file does not exist'):
        module.start(context(nav2_params_file=str(tmp_path / 'missing.yaml')))
