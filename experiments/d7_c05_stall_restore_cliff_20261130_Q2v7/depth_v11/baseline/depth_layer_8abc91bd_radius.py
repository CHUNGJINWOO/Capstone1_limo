"""Depth 전용 costmap 레이어 설정(Claude-05, 2026-11-30). d5_central이 depth_obstacles:=true일 때만 부른다.

왜 따로 두는가
  LiDAR와 Depth를 같은 ObstacleLayer에 넣으면, LiDAR 높이(바닥에서 약 0.17 m)의 지우기 광선이 그보다 낮은
  Depth 장애물 칸까지 지운다(2차원 격자라 높이를 구분하지 못한다). 전용 VoxelLayer를 만들고
  combination_method 1(Max)로 합치면 LiDAR 레이어의 '빈 칸'이 Depth 레이어의 장애물을 덮지 못한다.
  Depth 레이어의 장애물은 **카메라 광선이 그 높이(voxel)를 실제로 지나갈 때만** 지워진다.
  그래서 카메라 시야를 벗어난(가까운 사각·옆) 낮은 장애물이 격자에 남는다.

입력(기존 필터 limo_depth_obstacles의 출력, 점의 좌표계 = 카메라 광학 프레임 → 광선 원점이 카메라 위치)
  /depth_obstacles/points          높이 대역 안의 점. 표시(marking)만 한다.
  /depth_obstacles/clearing_points 거리 안의 유효 점 전체. 지우기(clearing)만 한다.
  값이 없는 화소(0·NaN)는 어떤 광선도 만들지 않는다 → 관측하지 않은 곳을 빈 곳으로 만들지 않는다.

알려진 한계(보고에 함께 적는다)
  - 전역 costmap은 SLAM 지도 크기가 바뀌면 모든 레이어가 초기화된다(Nav2 Humble StaticLayer의 resize).
    그때 시야 밖의 Depth 장애물은 전역 격자에서 사라지고 다시 보일 때 표시된다. 지역 costmap(rolling)은 유지한다.
  - expected_update_rate를 두지 않는다: Depth가 끊겨도 costmap은 멈추지 않는다(끊김 판정은 Central ingress가 한다).
"""

import os

LAYER = 'depth_camera_layer'
# 계획기(전역 costmap)의 로봇 반경 [m]. 지역 costmap(제어기·Spin·BackUp의 충돌 검사)은 0.18 그대로다.
# 왜: 계획기는 점유 칸 중심에서 robot_radius 밖이면 지나갈 수 있다고 본다. 충돌 검사는 반경 0.18 m 원의 둘레가
#   점유 칸(0.05 m)에 **닿기만 해도** 충돌이라, 중심 거리 약 0.215 m(0.18 + 칸 반대각선 0.035) 안은 모든 동작이
#   거부된다. 그 사이로 경로가 지나가면 로봇이 들어간 뒤 주행·회전·후진이 모두 막혀 교착한다(Gazebo dp8: 0.20–0.21 m).
#   낮은 장애물 표시를 지우지 않는 구성에서는 이 상태가 풀리지 않는다.
# 값 0.25 = 게이트의 목표 지점 여유(robot_radius 0.18 + goal_clearance_margin 0.07)와 같다. 계획이 더 멀리 돌 뿐
#   감지 기준·충돌 검사·속도는 바꾸지 않는다. 대가: 계획이 지나갈 수 있는 최소 폭이 약 0.36 m → 0.50 m.
PLANNER_RADIUS = 0.25
# costmap 지우기를 뺀 복구 트리(이유는 파일 머리말). Depth 레이어를 켤 때만 쓴다.
BT_XML = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'depth_nav_to_pose_bt.xml')
MARK_TOPIC = '/depth_obstacles/points'
CLEAR_TOPIC = '/depth_obstacles/clearing_points'


def layer_params(mark_max_m=2.0, clear_max_m=2.5):
    """레이어 하나의 매개변수. 표시 거리를 지우기 거리보다 짧게 둔다(먼 점은 오차가 커서 새 장애물로 만들지 않고,
    지우기에는 쓴다). 지우기 거리가 표시 거리보다 짧으면 지울 수 없는 칸이 생기므로 거부한다."""
    if not 0.2 < mark_max_m <= clear_max_m <= 4.0:
        raise ValueError('0.2 < mark_max_m <= clear_max_m <= 4.0 이어야 합니다: %r, %r' % (mark_max_m, clear_max_m))
    # 높이 범위 제한은 필터가 이미 했으므로 costmap 쪽은 넓게 둔다(두 곳에 다른 문턱을 두지 않는다).
    common = {'data_type': 'PointCloud2', 'observation_persistence': 0.0,
              'min_obstacle_height': -10.0, 'max_obstacle_height': 10.0}
    return {
        'plugin': 'nav2_costmap_2d::VoxelLayer', 'enabled': True, 'publish_voxel_map': False,
        # 높이 0~0.8 m를 0.05 m씩 16칸. unknown_threshold 15: 한 칸이라도 관측되면 그 기둥을 '알려짐'으로 본다.
        'origin_z': 0.0, 'z_resolution': 0.05, 'z_voxels': 16, 'mark_threshold': 0, 'unknown_threshold': 15,
        # footprint_clearing 끔: 켜면 로봇 반경(0.18 m) 안의 칸을 지운다. 낮은 장애물은 그 거리에서 카메라에 보이지
        # 않아 다시 표시되지 않으므로, 옆을 지나가는 순간 장애물이 사라진다(Gazebo dp5에서 표시 소실 뒤 접촉).
        # 필터가 로봇 자신(self_radius 0.19 m)을 표시하지 않으므로 차체 때문에 필요한 지우기가 아니다.
        # 대가: 잘못 표시된 칸이 로봇 가까이에 남으면 계획이 막힐 수 있고, 카메라가 다시 보아야 지워진다.
        'combination_method': 1, 'footprint_clearing_enabled': False, 'max_obstacle_height': 10.0,
        'observation_sources': 'depth_mark depth_clear',
        'depth_mark': dict(common, topic=MARK_TOPIC, marking=True, clearing=False,
                           obstacle_min_range=0.0, obstacle_max_range=float(mark_max_m)),
        'depth_clear': dict(common, topic=CLEAR_TOPIC, marking=False, clearing=True,
                            raytrace_min_range=0.0, raytrace_max_range=float(clear_max_m)),
    }


def apply(base, mark_max_m=2.0, clear_max_m=2.5):
    """d5_central이 덮어쓰기를 마친 Nav2 매개변수 dict에 두 costmap의 Depth 레이어를 넣고 같은 dict를 돌려준다.

    예상과 다른 구성(레이어 이름 중복, inflation_layer 없음)이면 아무것도 바꾸지 않고 ValueError를 낸다.
    bt_navigator의 기본 트리는 BT_XML(costmap 지우기 없음)로, 전역 costmap의 robot_radius는 PLANNER_RADIUS 이상으로
    바꾼다. 속도·지역 costmap 반경·inflation·LiDAR 레이어 값은 바꾸지 않는다.
    """
    targets = []
    for key in ('local_costmap', 'global_costmap'):
        try:
            params = base[key][key]['ros__parameters']
            plugins = params['plugins']
        except (KeyError, TypeError):
            raise ValueError('DEPTH_LAYER_CONFIG: %s의 ros__parameters.plugins를 찾을 수 없습니다' % key)
        if not isinstance(plugins, list) or plugins.count('inflation_layer') != 1:
            raise ValueError('DEPTH_LAYER_CONFIG: %s plugins에 inflation_layer가 하나 있어야 합니다: %r' % (key, plugins))
        if LAYER in plugins or LAYER in params:
            raise ValueError('DEPTH_LAYER_CONFIG: %s에 %s가 이미 있습니다' % (key, LAYER))
        targets.append(params)
    try:
        navigator = base['bt_navigator']['ros__parameters']
        navigator['default_nav_to_pose_bt_xml']
    except (KeyError, TypeError):
        raise ValueError('DEPTH_LAYER_CONFIG: bt_navigator.default_nav_to_pose_bt_xml을 찾을 수 없습니다')
    if not os.path.isfile(BT_XML):
        raise ValueError('DEPTH_LAYER_CONFIG: 복구 트리 파일이 없습니다: %s' % BT_XML)
    planner_side = targets[1]                              # global_costmap
    radius, inflation = planner_side.get('robot_radius'), (planner_side.get('inflation_layer') or {}).get('inflation_radius')
    if not isinstance(radius, (int, float)) or not isinstance(inflation, (int, float)) or inflation < max(radius, PLANNER_RADIUS):
        raise ValueError('DEPTH_LAYER_CONFIG: 전역 robot_radius·inflation_radius(>= %.2f)를 확인할 수 없습니다: %r %r'
                         % (PLANNER_RADIUS, radius, inflation))
    layer = layer_params(mark_max_m, clear_max_m)          # 모두 확인한 뒤에만 바꾼다
    planner_side['robot_radius'] = max(float(radius), PLANNER_RADIUS)
    navigator['default_nav_to_pose_bt_xml'] = BT_XML
    for params in targets:
        plugins = list(params['plugins'])
        plugins.insert(plugins.index('inflation_layer'), LAYER)   # 장애물을 합친 뒤에 팽창한다
        params['plugins'] = plugins
        params[LAYER] = {k: (dict(v) if isinstance(v, dict) else v) for k, v in layer.items()}
    return base
