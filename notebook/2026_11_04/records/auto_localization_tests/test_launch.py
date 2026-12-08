import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import GroupAction

ROOT = Path(__file__).resolve().parents[2]
PACKAGE = ROOT/'01_자동맵핑/LIMO_COPY/capstone_ws/src/limo_auto_mapping'
BASELINE = ROOT.parents[1]/'capstone_ws_10_21/src/limo_capstone'


def module(path):
    spec = importlib.util.spec_from_file_location('test_launch_loaded', path)
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


@pytest.mark.parametrize('gate', ['true', 'false'])
def test_manual_and_gated_start_preserve_nav2_compatibility(monkeypatch, gate):
    launch = module(PACKAGE/'launch/auto_mapping.launch.py')
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda name:
                        str(BASELINE) if name == 'limo_capstone' else get_package_share_directory(name))
    monkeypatch.setattr(launch, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(launch, 'IncludeLaunchDescription', lambda *a, **kw: kw)
    args = {'use_sim_time': 'false', 'posegraph': '', 'start_pose': '',
            'require_localization_ready': gate}
    monkeypatch.setattr(launch, 'LaunchConfiguration', lambda name: NS(perform=lambda _: args[name]))
    result = launch.start(None)
    forwarded = dict(result[1]['launch_arguments'])
    assert forwarded['use_composition'] == 'False'
    assert result[2]['parameters'][0]['require_localization_ready'] == (gate == 'true')
    assert result[0]['parameters'][0]['mode'] == 'mapping'
    upstream = module(Path(get_package_share_directory('nav2_bringup'))/'launch/navigation_launch.py')
    group = next(e for e in upstream.generate_launch_description().entities if isinstance(e, GroupAction))
    context = LaunchContext()
    context.launch_configurations.update(forwarded)
    assert group.condition.evaluate(context)


def test_resume_launch_is_parseable_without_starting_nodes():
    launch = module(PACKAGE/'launch/auto_resume.launch.py')
    assert len(launch.generate_launch_description().entities) == 5
