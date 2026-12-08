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

Depth를 켤 때 함께 바뀌는 것 여섯 가지(모두 depth_obstacles:=true에서만)
  1. 두 costmap의 Depth 레이어는 footprint 지우기를 끈다(가까이에서 다시 볼 수 없는 장애물을 로봇이 지나가며 지우지 않게).
  2. 기본 복구 트리에서 costmap 지우기를 뺀다(같은 이유).
  3. 제어기(RPP)가 더 앞에서 멈춘다: 충돌 예측 시간을 1.0 s에서 2.0 s로 늘린다(줄이지는 않는다).
     Humble 1.1.20의 RPP는 격자 한 칸(0.05 m)씩, 예측 시간 안의 칸만 검사해서 1.0 s에서는 현재 위치 앞
     0.05 m(속도 0.10 이하)~0.10 m(0.14)만 본다. 그러면 로봇이 충돌 판정 범위(중심에서 약 0.215 m) 가장자리까지
     간 뒤 멈추고, 그 자리에서는 제자리 회전·후진도 같은 충돌 검사에 걸려 거부된다(Gazebo dp8 교착).
     2.0 s에서는 0.15~0.25 m 앞을 보므로 회전·후진할 여유가 남은 곳에서 멈춘다.
  4. 전역 costmap의 팽창 비용을 넓힌다(inflation_radius 0.45 이상, cost_scaling_factor 4.0 이하; 이미 더 보수적이면 그대로).
     통행 불가(lethal·inscribed) 범위는 같고 비용만 멀리까지 남아, 계획 경로가 장애물에서 더 떨어진다.
     계획 경로가 장애물에 바짝 붙으면 위 3의 제어기 검사가 그 경로를 계속 거부해 제자리에 머문다(Gazebo ds2).
  5. 전역 costmap을 로봇 중심 고정 창(40 × 40 m)으로 바꾼다. 고정 창이 아니면 SLAM 지도 크기가 바뀔 때마다 모든 레이어가
     초기화돼(StaticLayer resize) 시야 밖의 Depth 장애물이 전역에서만 사라지고, 계획기는 local(제어기)이 기억하는 장애물을
     지나는 경로를 계속 낸다(재검증 정지 표본의 경로: 전역 0.46~0.69 m 비어 있음, local 0.03~0.23 m).
  6. 제어기가 계획 경로를 더 가깝게 따라간다: lookahead_dist 0.3 m 이하, 경로 방향과 0.35 rad보다 어긋나면 먼저 제자리 회전.
     충돌 예측 2.0 s의 검사 거리(0.15~0.25 m)는 0.3 m 안이라 줄지 않는다.
     속도 한도·robot_radius·local 팽창·Safety Gate는 바꾸지 않는다.

알려진 한계(보고에 함께 적는다)
  - 좁은 통로에서는 더 먼 곳까지 검사하는 만큼 제어기가 목표를 더 자주 포기할 수 있다.
  - 전역 costmap은 SLAM 지도 크기가 바뀌면 모든 레이어가 초기화된다(Nav2 Humble StaticLayer의 resize).
    그때 시야 밖의 Depth 장애물은 전역 격자에서 사라지고 다시 보일 때 표시된다. 지역 costmap(rolling)은 유지한다.
  - expected_update_rate를 두지 않는다: Depth가 끊겨도 costmap은 멈추지 않는다(끊김 판정은 Central ingress가 한다).
"""

import os

LAYER = 'depth_camera_layer'
# costmap 지우기를 뺀 복구 트리(이유는 파일 머리말). Depth 레이어를 켤 때만 쓴다.
BT_XML = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'depth_nav_to_pose_bt.xml')
MARK_TOPIC = '/depth_obstacles/points'
CLEAR_TOPIC = '/depth_obstacles/clearing_points'
# RPP 충돌 예측 시간(초). 이 값보다 짧게 설정돼 있을 때만 이 값으로 늘린다.
STOP_HORIZON_S = 2.0
# 전역 costmap 팽창(비용만). 반경은 이 값 이상, 감소 계수는 이 값 이하로 맞춘다.
PLAN_INFLATION_M, PLAN_COST_SCALING = 0.45, 4.0
# 전역 고정 창 한 변(m, 정수). 지도(현재 시험 세계 약 17 × 11 m)가 창 안에 들어와야 한다. 이미 더 크면 그대로.
GLOBAL_WINDOW_M = 40
# 경로 추종: lookahead(m)와 '먼저 회전' 문턱(rad)은 이 값 이하로만 맞춘다.
FOLLOW_LOOKAHEAD_M, ROTATE_FIRST_RAD = 0.30, 0.35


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


def apply(base, mark_max_m=2.0, clear_max_m=2.5, stop_horizon_s=STOP_HORIZON_S):
    """d5_central이 덮어쓰기를 마친 Nav2 매개변수 dict에 두 costmap의 Depth 레이어를 넣고 같은 dict를 돌려준다.

    예상과 다른 구성(레이어 이름 중복, inflation_layer 없음)이면 아무것도 바꾸지 않고 ValueError를 낸다.
    bt_navigator의 기본 트리는 BT_XML(costmap 지우기 없음)로 바꾼다. RPP의 충돌 예측 시간은 stop_horizon_s보다 짧으면 늘린다(길면 그대로).
    속도·robot_radius·local 팽창·LiDAR 레이어 값은 바꾸지 않는다.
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
    try:
        follow = base['controller_server']['ros__parameters']['FollowPath']
        plugin, horizon = str(follow['plugin']), float(follow['max_allowed_time_to_collision_up_to_carrot'])
        lookahead = float(follow['lookahead_dist'])
        rotate_min = float(follow.get('rotate_to_heading_min_angle', 0.785))      # RPP 기본값
    except (KeyError, TypeError, ValueError):
        raise ValueError('DEPTH_LAYER_CONFIG: controller_server FollowPath의 plugin·충돌 예측 시간을 찾을 수 없습니다')
    if 'RegulatedPurePursuit' not in plugin:
        raise ValueError('DEPTH_LAYER_CONFIG: 일찍 멈추기는 RPP 제어기에서만 확인했습니다: %s' % plugin)
    if not 1.0 <= stop_horizon_s <= 3.0:
        raise ValueError('1.0 <= stop_horizon_s <= 3.0 이어야 합니다: %r' % stop_horizon_s)
    try:
        inflation = targets[1]['inflation_layer']            # global_costmap
        radius, scaling = float(inflation['inflation_radius']), float(inflation['cost_scaling_factor'])
    except (KeyError, TypeError, ValueError):
        raise ValueError('DEPTH_LAYER_CONFIG: global_costmap inflation_layer의 반경·감소 계수를 찾을 수 없습니다')
    layer = layer_params(mark_max_m, clear_max_m)          # 모두 확인한 뒤에만 바꾼다
    glob = targets[1]
    glob['rolling_window'] = True
    glob['width'] = max(int(glob.get('width', 0)), GLOBAL_WINDOW_M)
    glob['height'] = max(int(glob.get('height', 0)), GLOBAL_WINDOW_M)
    inflation['inflation_radius'] = max(radius, PLAN_INFLATION_M)
    inflation['cost_scaling_factor'] = min(scaling, PLAN_COST_SCALING)
    navigator['default_nav_to_pose_bt_xml'] = BT_XML
    follow['max_allowed_time_to_collision_up_to_carrot'] = max(horizon, float(stop_horizon_s))
    follow['lookahead_dist'] = min(lookahead, FOLLOW_LOOKAHEAD_M)
    if follow.get('use_rotate_to_heading') is True:          # 제자리 회전을 쓰지 않는 구성은 바꾸지 않는다
        follow['rotate_to_heading_min_angle'] = min(rotate_min, ROTATE_FIRST_RAD)
    for params in targets:
        plugins = list(params['plugins'])
        plugins.insert(plugins.index('inflation_layer'), LAYER)   # 장애물을 합친 뒤에 팽창한다
        params['plugins'] = plugins
        params[LAYER] = {k: (dict(v) if isinstance(v, dict) else v) for k, v in layer.items()}
    return base
