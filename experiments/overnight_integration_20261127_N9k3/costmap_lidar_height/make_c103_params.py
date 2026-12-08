#!/usr/bin/env python3
"""배포본 C103 병합 함수(c103_mapping.mapping_parameters)를 그대로 써서 standalone costmap 설정을 만든다.
인자: <local|global> <deployed|fixed> <출력 yaml>. fixed = obstacle_layer·memory_layer 의 계층 min_obstacle_height 와
LiDAR 소스(scan, scan_clear)의 min_obstacle_height 를 -0.10 m 로 낮춘 *시험 후보*(운영 설정 미변경)."""
import sys
from pathlib import Path
import yaml
HERE = Path(__file__).resolve().parent; SRC = HERE.parent / 'deployed_reconstruct/src/limo_capstone'
sys.path.insert(0, str(SRC))
from limo_capstone.c103_mapping import mapping_parameters
which, variant, out = sys.argv[1:4]
params, _ = mapping_parameters(SRC / 'config/integrated_nav2_params.yaml', SRC / 'config/c103_mapping_overlay.yaml', True)
p = params[f'{which}_costmap'][f'{which}_costmap']['ros__parameters']
p['use_sim_time'] = True; p['always_send_full_costmap'] = True; p['publish_frequency'] = 2.0
if variant == 'fixed':
    for layer, srcs in (('obstacle_layer', ['scan']), ('memory_layer', ['scan_clear'])):
        p[layer]['min_obstacle_height'] = -0.10
        for s in srcs:
            p[layer][s]['min_obstacle_height'] = -0.10
if which == 'global':
    p['static_layer']['map_topic'] = '/map'
yaml.safe_dump({'/costmap/costmap': {'ros__parameters': p}}, open(out, 'w'))
