"""Build the C103 Nav2 overlay on top of the existing real Depth parameters."""
import copy
import hashlib
from pathlib import Path

import yaml


def mapping_parameters(base_path, overlay_path, memory_enabled):
    base_bytes = Path(base_path).read_bytes()
    overlay_bytes = Path(overlay_path).read_bytes()
    params = yaml.safe_load(base_bytes)
    overlay = yaml.safe_load(overlay_bytes)
    controller = params['controller_server']['ros__parameters']['FollowPath']
    controller.update(overlay['follow_path'])
    smoother = params.setdefault('velocity_smoother', {}).setdefault('ros__parameters', {})
    smoother.update(overlay['smoother'])
    layers = {}
    for name in ('local_costmap', 'global_costmap'):
        costmap = params[name][name]['ros__parameters']
        if memory_enabled:
            costmap['plugins'].insert(costmap['plugins'].index('inflation_layer'), 'memory_layer')
            costmap['memory_layer'] = copy.deepcopy(overlay['memory_layer'])
        layers[name] = {'global_frame': costmap['global_frame'], 'plugins': costmap['plugins']}
    evidence = {
        'costmaps': layers, 'memory_enabled': memory_enabled,
        'controller_desired_linear_vel': controller['desired_linear_vel'],
        'smoother_limits': overlay['smoother'],
        'base_sha256': hashlib.sha256(base_bytes).hexdigest(),
        'overlay_sha256': hashlib.sha256(overlay_bytes).hexdigest(),
    }
    return params, evidence
