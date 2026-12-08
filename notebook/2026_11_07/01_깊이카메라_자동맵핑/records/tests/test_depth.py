import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest
import yaml
from launch import LaunchContext
from limo_depth_obstacles.filtering import filter_points
from limo_depth_obstacles.configuration import add_camera_layer, checked_extrinsics
from limo_auto_mapping.depth_gate import depth_issue

BASE = Path(__file__).resolve().parents[2]


def optical_transform():
    return NS(translation=NS(x=0., y=0., z=.2), rotation=NS(x=-.5, y=.5, z=-.5, w=.5))


def test_filter_uses_body_height_and_keeps_true_camera_ray_origin():
    p = [[0, 0, 1], [0, .18, 1], [0, -.4, 1], [float('nan'), 0, 1],
         [0, 0, float('inf')], [0, 0, .1], [0, 0, 3]]
    marked, clear, counts = filter_points(p, optical_transform(), .2, 2.5, .025, .35, .19)
    np.testing.assert_allclose(marked, [[0, 0, 1]])
    assert len(clear) == 3 and counts['valid_points'] == 3
    assert counts['obstacle_points'] == 1


def test_no_returns_does_not_create_clearing_rays():
    marked, clear, _ = filter_points([[float('nan')]*3], optical_transform(), .2, 2.5, .025, .35, .19)
    assert len(marked) == len(clear) == 0


def test_camera_tf_and_self_mask_are_checked():
    t = optical_transform()
    # .21m forward but .35m self mask: self body is excluded from marking, true return retained.
    marked, clear, _ = filter_points([[0, 0, .21]], t, .2, 2.5, .025, .35, .35)
    assert len(marked) == 0 and len(clear) == 1
    t.rotation = NS(x=0., y=0., z=0., w=0.)
    with pytest.raises(ValueError):
        filter_points([[0, 0, 1]], t, .2, 2.5, .025, .35, .19)


def test_nav2_addition_preserves_lidar_and_inflation_and_separates_mark_clear():
    path = BASE/'src/limo_auto_mapping/config/nav2_mapping_slow.yaml'
    source = yaml.safe_load(path.read_text())
    new = add_camera_layer(source, {'min_range': .2, 'max_range': 2.5})
    for k in ('local_costmap', 'global_costmap'):
        a, b = source[k][k]['ros__parameters'], new[k][k]['ros__parameters']
        for key in a:
            if key != 'plugins':
                assert a[key] == b[key]
        assert b['plugins'][-2:] == ['depth_camera_layer', 'inflation_layer']
        camera = b['depth_camera_layer']
        assert camera['combination_method'] == 1
        assert camera['depth_mark']['marking'] and not camera['depth_mark']['clearing']
        assert camera['depth_clear']['clearing'] and not camera['depth_clear']['marking']
    assert new['controller_server'] == source['controller_server']


@pytest.mark.parametrize('payload,received,ros_now,code', [
    (None, 10, 100, 'DEPTH_MISSING'),
    ({'state': 'ready', 'source_stamp_sec': 100}, 8, 100, 'DEPTH_STATUS_STALE'),
    ({'state': 'ready', 'source_stamp_sec': 90}, 10, 100, 'DEPTH_SOURCE_STALE'),
    ({'state': 'ready', 'source_stamp_sec': float('nan')}, 10, 100, 'DEPTH_INVALID_STATUS'),
    ({'state': 'error', 'code': 'TF_ERROR'}, 10, 100, 'DEPTH_NOT_READY'),
    ({'state': 'ready', 'source_stamp_sec': 100}, 10, 100, None)])
def test_camera_gate_requires_fresh_source_not_just_heartbeat(payload, received, ros_now, code):
    issue = depth_issue(payload, received, 10, ros_now, 1.5)
    assert (issue[0] if issue else None) == code


def test_extrinsic_example_cannot_be_started_as_fake_calibration():
    example = yaml.safe_load((BASE/'src/limo_depth_obstacles/config/camera_extrinsics.example.yaml').read_text())
    with pytest.raises(ValueError):
        checked_extrinsics(example)
    example.update(calibrated=True, x=.1, y=0., z=.2, roll=0., pitch=0., yaw=0.)
    assert '--child-frame-id' in checked_extrinsics(example)
    example['x'] = float('nan')
    with pytest.raises(ValueError):
        checked_extrinsics(example)


def test_depth_launch_generates_params_and_enables_server_gate(tmp_path, monkeypatch):
    spec = importlib.util.spec_from_file_location('depth_mapping_launch',
        BASE/'src/limo_auto_mapping/launch/auto_mapping.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    capstone = tmp_path/'capstone';(capstone/'config').mkdir(parents=True)
    (capstone/'config/slam_params.yaml').write_text('slam_toolbox:\n  ros__parameters: {}')
    shares = {'limo_capstone': capstone, 'limo_auto_mapping': BASE/'src/limo_auto_mapping',
              'limo_depth_obstacles': BASE/'src/limo_depth_obstacles', 'nav2_bringup': tmp_path}
    monkeypatch.setattr(module, 'get_package_share_directory', lambda k: str(shares[k]))
    context = LaunchContext()
    context.launch_configurations.update(nav2_profile='slow', nav2_params_file='', use_sim_time='false',
        posegraph='', start_pose='', require_localization_ready='false', use_depth_camera='true')
    actions = module.start(context)
    nav = dict(actions[2].launch_arguments)['params_file']
    generated = yaml.safe_load(Path(nav).read_text())
    assert 'depth_camera_layer' in generated['local_costmap']['local_costmap']['ros__parameters']['plugins']
    assert len(actions) == 6
    # 이 시험이 생성한 임시 설정 폴더만 정리한다.
    import shutil
    shutil.rmtree(Path(nav).parent)
