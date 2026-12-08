"""SIM_ONLY: reuse the r8 Office launch while Agent owns SLAM startup."""
import importlib.util
from pathlib import Path
from launch.actions import IncludeLaunchDescription
from launch import LaunchContext


def generate_launch_description():
    root = Path(__file__).resolve().parents[2]
    source = root / 'experiments/safety_chain_fix_20261113/office/office_limo_r8.launch.py'
    spec = importlib.util.spec_from_file_location('existing_office_r8', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    launch = module.generate_launch_description()
    candidates = []
    for entity in launch.entities:
        if isinstance(entity, IncludeLaunchDescription):
            parts = entity.launch_description_source._LaunchDescriptionSource__location
            location = ''.join(LaunchContext().perform_substitution(part) for part in parts)
            if location.endswith('/slam_toolbox/launch/online_async_launch.py'):
                candidates.append(entity)
    if len(candidates) != 1:
        raise RuntimeError('expected exactly one existing SLAM launch; refusing ambiguous profile')
    launch.entities.remove(candidates[0])
    return launch
