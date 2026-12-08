#!/usr/bin/env python3
"""배포본 local_costmap 설정(integrated_nav2_params.yaml)을 standalone nav2_costmap_2d 노드(/costmap/costmap)용으로 옮긴다.
목적: 실차 bag 의 /scan 과 TF 를 재생했을 때 LiDAR 장애물이 costmap 에 표시되는지 확인(Nav2 ObstacleLayer 의 높이 필터 영향).
인자: <원본 yaml> <출력 yaml> [scan 의 min_obstacle_height(생략하면 설정에 없음 = Humble 기본 0.0)]
좌표계: global_frame=odom, 높이는 odom 좌표 z[m] 로 비교된다(base_footprint 가 odom 의 z=0 평면에 있다)."""
import sys, yaml
src, dst = sys.argv[1], sys.argv[2]
p = yaml.safe_load(open(src))['local_costmap']['local_costmap']['ros__parameters']
p['use_sim_time'] = True                       # bag --clock 사용
p['plugins'] = ['obstacle_layer', 'inflation_layer']
p['obstacle_layer']['observation_sources'] = 'scan'   # bag 에는 depth/bumper 토픽이 없으므로 LiDAR 만 본다
p['update_frequency'] = 5.0; p['publish_frequency'] = 2.0; p['always_send_full_costmap'] = True
if len(sys.argv) > 3 and sys.argv[3] != '-':
    p['obstacle_layer']['scan']['min_obstacle_height'] = float(sys.argv[3])
if len(sys.argv) > 4:                          # 계층(layer) 전체 min_obstacle_height
    p['obstacle_layer']['min_obstacle_height'] = float(sys.argv[4])
yaml.safe_dump({'/costmap/costmap': {'ros__parameters': p}}, open(dst, 'w'))
