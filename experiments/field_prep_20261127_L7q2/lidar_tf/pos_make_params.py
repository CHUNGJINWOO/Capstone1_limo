#!/usr/bin/env python3
"""위치 대조용 local costmap 설정: 배포본 C103 병합 설정에서 LiDAR obstacle_layer 만 남긴다(Depth·기억·팽창 제외 → 치명 셀=LiDAR 근거).
변형: deployed(그대로) · c2(계층과 scan 소스의 min_obstacle_height -0.10) · c1(설정은 그대로, TF 는 재발행기가 바꾼다).
인자: <deployed|c2|c1> <출력 yaml>"""
import sys
from pathlib import Path
import yaml
SRC = Path(__file__).resolve().parents[2] / 'overnight_integration_20261127_N9k3/deployed_reconstruct/src/limo_capstone'
sys.path.insert(0, str(SRC))
from limo_capstone.c103_mapping import mapping_parameters
variant, out = sys.argv[1:3]
params, _ = mapping_parameters(SRC / 'config/integrated_nav2_real_depth_params.yaml', SRC / 'config/c103_mapping_overlay.yaml', True)
p = params['local_costmap']['local_costmap']['ros__parameters']
p.update(use_sim_time=True, plugins=['obstacle_layer'], publish_frequency=2.0, update_frequency=5.0, always_send_full_costmap=True)
p['obstacle_layer']['observation_sources'] = 'scan'
if variant == 'c2':
    p['obstacle_layer']['min_obstacle_height'] = -0.10
    p['obstacle_layer']['scan']['min_obstacle_height'] = -0.10
yaml.safe_dump({'/costmap/costmap': {'ros__parameters': p}}, open(out, 'w'))
