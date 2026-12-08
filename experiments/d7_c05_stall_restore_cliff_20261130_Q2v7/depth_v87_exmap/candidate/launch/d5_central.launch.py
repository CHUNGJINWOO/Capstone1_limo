"""D5 Central 그래프: D3 최종본(수신·Fence·TF 감시·SLAM 또는 AMCL) + Nav2 + 로컬 IPC + 목표 게이트 + (선택) explore_lite.

실행 환경: candidate/central/run_isolated.sh(D3 runner, 무수정)로만 실행한다 — lo-only netns, 필요 시 사설 /dev/shm, D3 전용 XML.
명령 경로: Nav2 controller → velocity_smoother → /central/cmd_vel → central_local → (IPC) → central_net CommandBinder → CmdEnvelope →
          Edge Gate. 이 그래프에는 /cmd_vel·/cmd_vel_raw·/fleet/nav_cmd_vel 발행자가 없다.
목표 경로: 웹/Fleet → /d5/goal/request, explore_lite → /d5/gate/frontier/navigate_to_pose → 목표 게이트 → /d5/nav2/navigate_to_pose.
          Nav2의 공개 이름(/navigate_to_pose, /navigate_through_poses, /goal_pose)은 비공개·무효 이름으로 바꾼다.
재사용(무수정): nav2_bringup navigation_launch.py, 기존 integrated_nav2_lidar_only_slow_params.yaml(NavFn A*), explore_lite 설정.
실패 정책: D3 구성요소·D5 프로세스가 하나라도 끝나면 전체 그래프를 닫는다. 재시작은 새 central_session(이전 목표 무효)이다.
"""
import hashlib
import json
import os
import stat
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

HERE = Path(__file__).resolve().parent
CAND = HERE.parent
sys.path.insert(0, str(CAND / 'gate'))
import safety_profile                                   # noqa: E402  (SP1 프로파일 정의: 게이트와 같은 파일)
sys.path.insert(0, str(HERE))
import lifecycle_policy                                 # noqa: E402  [V3] 프로세스 종료 정책(묶음별 영향 범위)
LEAVES = ('send_goal', 'get_result', 'cancel_goal', 'feedback', 'status')
FRONTIER_CHOICES = ('stock', 'p1')
# [Claude-05 2026-11-30 실차 P1 선택 경로] 실시간 시계에서 P1을 열 수 있는 안전 프로파일. real_no_drive는 주행 승인이
# 불가능한 프로파일(drive=False)이라 탐색이 시작되지 않는다(노드 기동 점검용). mock·development는 실차 경로가 아니라 제외한다.
P1_REAL_PROFILES = ('real_no_drive', 'real_drive')


def p1_real_field_problem(sim, frontier, explore, safety_name, nav_profile):
    """p1_real_field:=true를 받아도 되는 구성인지. None이면 통과, 아니면 거부 사유.

    왜 조건을 묶는가: 선택 하나만으로 열리면 시험하지 않은 조합이 실차에서 움직인다. 그래서
      * 실시간 시계의 P1 자동 맵핑에서만 의미가 있다(다른 곳에서 주면 조용히 무시하지 않고 거부).
      * 안전 프로파일은 실차용만. 주행 승인 증거(시계·Safety Gate·Watchdog·Edge Gate·선언)는 그대로 요구된다.
      * nav_profile=o6: Gazebo에서 P1과 함께 확인한 유일한 제어기 조합.
    제어기 costmap 충돌 검사는 실차 프로파일에서 이미 항상 켜진다(rpp_collision_check, 끄면 시작 거부).
    이 함수는 판정만 한다. 속도·승인 경로를 바꾸지 않는다."""
    if sim:
        return 'P1_REAL_FIELD_ON_SIM_CLOCK'
    if frontier != 'p1':
        return 'P1_REAL_FIELD_REQUIRES_FRONTIER_P1'
    if explore != 'true':
        return 'P1_REAL_FIELD_REQUIRES_EXPLORE'
    if safety_name not in P1_REAL_PROFILES:
        return 'P1_REAL_FIELD_PROFILE:%s (가능: %s)' % (safety_name, ','.join(P1_REAL_PROFILES))
    if nav_profile != 'o6':
        return 'P1_REAL_FIELD_REQUIRES_NAV_PROFILE_O6'
    return None


def p1_frontier_process(context_values, sim, explore_params, remappings, run_dir, real_field=False):
    """[Claude-05 A1] P1 Frontier 직렬화 후보 실행 파일을 고정 해시로 확인한 뒤 ExecuteProcess를 만든다.

    왜 실행 파일 '경로 + SHA-256'인가: P1 후보는 explore_lite 패키지를 고친 별도 빌드(Codex, p1/bin/explore)라 패키지 이름으로는
    기존 explore_lite와 구별할 수 없다. 경로만 받으면 같은 경로의 다른 파일로 바뀌어도 모른다. 그래서 launch 인자로 기대 해시를
    받고 실행 직전에 다시 계산해 다르면 시작을 거부한다(환경변수로 고르던 이전 Gazebo 패치와 달리, 인자가 실행 기록에 남는다).
    동작 계약(후보 소스 explore.cpp 기준):
      serialize_frontier_goals:=true  목표 1개만 소유. 순위·좌표가 바뀌어도 활성 목표를 선점하지 않는다. 결과가 UNKNOWN이면 정지.
      start_paused:=true              시작 즉시 탐색하지 않는다. START·RESUME은 목표 게이트의 /explore/resume(Bool)만 연다.
      return_to_init:=false           직렬화 모드에서 필수(후보가 true면 예외로 종료).
    Frontier가 보내는 모든 목표는 기존과 같은 /d5/gate/frontier/navigate_to_pose(목표 게이트)로만 간다 — Nav2 직접 연결 없음.
    """
    if not sim and not real_field:
        # 기본은 그대로 sim 전용이다. 실시간 시계에서는 p1_real_field:=true를 명시하고 p1_real_field_problem()의 조건을
        # 모두 만족한 경우에만 real_field=True로 들어온다.
        raise ValueError('FRONTIER_P1_SIM_ONLY: P1 Frontier 후보는 시뮬레이션 시계 구성에서만 사용할 수 있습니다')
    exe = context_values['frontier_executable']
    want = context_values['frontier_sha256'].lower()
    if not exe or not os.path.isabs(exe):
        raise ValueError('FRONTIER_P1_EXECUTABLE_REQUIRED: frontier:=p1에는 절대 경로 frontier_executable이 필요합니다')
    if len(want) != 64 or any(c not in '0123456789abcdef' for c in want):
        raise ValueError('FRONTIER_P1_SHA256_REQUIRED: frontier_sha256에 64자리 16진수 해시가 필요합니다')
    info = os.lstat(exe)
    if stat.S_ISLNK(info.st_mode) or not stat.S_ISREG(info.st_mode) or not os.access(exe, os.X_OK):
        # 심볼릭 링크는 해시 확인 뒤 대상이 바뀔 수 있어 받지 않는다.
        raise ValueError('FRONTIER_P1_EXECUTABLE_INVALID: 일반 실행 파일이어야 합니다(심볼릭 링크 금지): %s' % exe)
    with open(exe, 'rb') as f:
        got = hashlib.sha256(f.read()).hexdigest()
    if got != want:
        raise ValueError('FRONTIER_P1_SHA256_MISMATCH: 기대 %s, 실제 %s' % (want[:16], got[:16]))
    # 노드 이름을 기존 explore_lite와 같게(explore_node) 고정해 매개변수 파일·/explore/resume 이름이 그대로 맞게 한다.
    cmd = [exe, '--ros-args', '-r', '__node:=explore_node', '--params-file', explore_params,
           '-p', 'use_sim_time:=%s' % str(sim).lower(), '-p', 'serialize_frontier_goals:=true',
           '-p', 'start_paused:=true', '-p', 'return_to_init:=false']
    for source, dest in remappings:
        cmd.extend(['-r', f'{source}:={dest}'])
    # 실행 기록(provenance): 어떤 파일·해시·인자로 Frontier를 띄웠는지 run_dir에 남긴다('x' — 덮어쓰기 금지).
    with (run_dir / 'frontier_selection.json').open('x') as f:
        record = {'frontier': 'p1', 'executable': exe, 'sha256': got, 'cmd': cmd}
        if real_field:                                      # 실차 선택을 썼다는 사실을 실행 기록에 남긴다(sim 기록 형식은 그대로)
            record['real_field'] = True
        json.dump(record, f, ensure_ascii=False, indent=1)
    return ExecuteProcess(cmd=cmd, output='screen')


def setup(context):
    get = lambda k: LaunchConfiguration(k).perform(context)
    mode = get('mode')
    profile = yaml.safe_load((CAND / 'central/central_remaps.yaml').read_text())['profiles'][mode]
    sim = profile['sim_time']
    saved = profile['map_owner'] == 'amcl'
    # SP1: 안전 프로파일이 감독 브리지·시계 감시를 정한다. 실행 인자는 필수 항목을 켤 수만 있고 끌 수 없다.
    safety, supervision, clock_sync = safety_profile.resolve_launch(
        get('safety_profile'), sim, {k: get(k) for k in ('supervision', 'clock_sync', 'require_safety_status')})
    config = Path(get('capstone_config'))
    run_dir = Path(get('run_dir')).resolve()
    ipc = get('ipc')
    # 공유 YAML은 읽기만 하고, 분산 구성에서 필요한 값만 덮어쓴 사본을 실행 폴더에 남긴다(provenance).
    base = yaml.safe_load((config / 'integrated_nav2_lidar_only_slow_params.yaml').read_text())
    overrides = {
        # 알고리즘 한계 ⊆ Edge 한계(vx 0~0.15, |wz| ≤ 0.5). Edge는 범위 밖 명령을 잘라 받지 않고 거부한다.
        ('velocity_smoother',): {'min_velocity': [0.0, 0.0, -0.45], 'max_velocity': [0.14, 0.0, 0.45]},
        ('behavior_server',): {'max_rotational_vel': 0.45},
        # 목표 게이트 정책(미지 통과 금지)과 같게: 계획기가 미지를 지나는 경로를 만들지 않는다.
        ('planner_server',): {'GridBased.allow_unknown': False},
        # 게이트가 costmap 전체를 매번 받도록(기본은 변경분 토픽만 갱신)
        ('global_costmap', 'global_costmap'): {'always_send_full_costmap': True},
    }
    for path, values in overrides.items():
        node = base
        for key in path:
            node = node[key]
        params = node['ros__parameters']
        for key, value in values.items():
            if '.' in key:
                plugin, leaf = key.split('.', 1)
                params[plugin][leaf] = value
            else:
                params[key] = value
    # nav_profile=o6: GAZEBO_OPEN_DEFECTS_20261122 D3의 시험된 후보(overlay nav2_overlay_d3_o6_rotate_poseprogress.yaml와 같은 값).
    # 원인: use_rotate_to_heading:false + allow_reversing:false면 RPP가 뒤쪽 목표로 전진 호를 그려 벽으로 간다(충돌 검사도 꺼짐).
    # O6은 제자리 회전을 켜고, 회전만 하는 동안 '진행 없음'으로 중단하지 않도록 PoseProgressChecker를 쓴다.
    # 공유 프로파일의 기본값은 담당자 결정 사항이라 D5에서만 덮어쓴다(기본 base).
    nav_profile = get('nav_profile')
    if nav_profile == 'o6':
        c = base['controller_server']['ros__parameters']
        c['progress_checker'] = {'plugin': 'nav2_controller::PoseProgressChecker', 'required_movement_radius': 0.12,
                                 'required_movement_angle': 0.5, 'movement_time_allowance': 5.0}
        c['FollowPath'].update(use_rotate_to_heading=True, rotate_to_heading_min_angle=0.785, allow_reversing=False)
        overrides[('controller_server', 'o6')] = 'use_rotate_to_heading + PoseProgressChecker'
    elif nav_profile != 'base':
        raise ValueError('nav_profile은 base 또는 o6')
    # [V6 2026-11-30] 제어기의 costmap 충돌 검사. 이 분산 구성에는 LiDAR 거리만으로 세우는 노드가 없다(공유 설정은
    # use_collision_detection:false, collision_monitor 미실행, Safety Gate의 거리 조건은 LiDAR odom을 요구하지 않는 구성에서만).
    # 그래서 실차 프로파일에서는 항상 켜고 끌 수 없다. 다른 프로파일은 이전 동작(끔)이 기본이며 'true'로 켤 수 있다.
    # 원리: 제어기가 앞쪽 주행 호를 local costmap(/scan 장애물층)에 대 보고 곧 충돌이 예상되면 속도를 내지 않는다.
    # 한계: LiDAR 높이 아래·위의 장애물, 낙차, 시야 밖은 보지 못한다. 실차 성능은 확인하지 않았다.
    real_profile = safety.name in ('real_drive', 'real_no_drive')
    collision_check = get('rpp_collision_check') or ('true' if real_profile else 'false')
    if collision_check not in ('true', 'false'):
        raise ValueError('rpp_collision_check는 true/false만 받는다: %r' % collision_check)
    if real_profile and collision_check != 'true':
        raise ValueError('RPP_COLLISION_CHECK_REQUIRED: 실차 프로파일에서는 제어기 충돌 검사를 끌 수 없습니다')
    if collision_check == 'true':
        base['controller_server']['ros__parameters']['FollowPath']['use_collision_detection'] = True
        overrides[('controller_server', 'rpp_collision_check')] = 'FollowPath.use_collision_detection=True'
    # 실차 P1 선택(기본 끔). 값이 true면 프로세스를 만들기 전에 조건을 모두 확인한다.
    p1_real = get('p1_real_field')
    if p1_real not in ('true', 'false'):
        raise ValueError('p1_real_field는 true/false만 받는다: %r' % p1_real)
    if p1_real == 'true':
        problem = p1_real_field_problem(sim, get('frontier'), get('explore'), safety.name, nav_profile)
        if problem:
            raise ValueError(problem)
    # [Depth] 선택(기본 끔): 두 costmap에 Depth 전용 레이어(11-07 방식, Claude-05 depth_layer)를 inflation 앞에 더한다.
    depth_obstacles = get('depth_obstacles')
    if depth_obstacles not in ('true', 'false'):
        raise ValueError('depth_obstacles는 true/false만 받는다: %r' % depth_obstacles)
    if depth_obstacles == 'true':
        if get('depth') != 'true':
            raise ValueError('depth_obstacles:=true는 depth:=true에서만 의미가 있습니다')
        sys.path.insert(0, str(CAND / 'central'))
        import depth_layer
        depth_layer.apply(base)
        overrides[('costmaps', 'depth_obstacles')] = depth_layer.LAYER
    nav_file = run_dir / 'd5_nav2_params.yaml'
    with nav_file.open('x') as f:
        f.write('# 생성 파일: integrated_nav2_lidar_only_slow_params.yaml + D5 덮어쓰기 %r\n' % overrides)
        yaml.safe_dump(base, f, sort_keys=False)

    if saved:
        # 불러올 지도가 미탐색 셀을 보존하는 설정인지 확인한다(fail-closed). trinary에서 회색 205의 점유 확률 50/255=0.19608이
        # free_thresh보다 작으면 자유 공간으로 읽힌다.
        meta = yaml.safe_load(Path(get('map_yaml')).resolve(strict=True).read_text())
        if not meta.get('negate', 0) and float(meta.get('free_thresh', 0.25)) > 50 / 255:
            raise ValueError('SAVED_MAP_UNKNOWN_AS_FREE: free_thresh %r > 0.196 — 미탐색 영역이 자유 공간이 됩니다. 다시 저장하세요.'
                             % meta.get('free_thresh'))
    d3_args = {'guard_policy': 'none', 'mode': mode, 'planner': 'external', 'frontier': 'false', 'scan_core': get('scan_core'),
               'capstone_config': str(config), 'tf_audit_executable': get('tf_audit_executable'), 'run_dir': str(run_dir),
               'depth': get('depth'), 'decoder_executable': get('decoder_executable'), 'map_yaml': get('map_yaml'),
               'amcl_params': get('amcl_params')}
    actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(CAND / 'central/central_replay.launch.py')),
                                        launch_arguments=d3_args.items())]
    if get('plan_only') == 'true':
        return actions
    py = ['python3', '-s', '-B']
    # 분산 Motion Watchdog 감독 브리지(선택). 죽으면 LIMO에서 하트비트가 끊겨 정지하며, 아래 guards로 그래프도 닫는다.
    bridge = ([ExecuteProcess(cmd=py + [str(CAND / 'gate/watchdog_bridge.py')], output='screen')]
              if supervision else [])
    local = ExecuteProcess(cmd=py + [str(CAND / 'edge_link/central_local.py'), '--ipc', ipc,
                                      '--age-log', str(run_dir / 'age_log.csv')]
                           + (['--sim-clock'] if sim else [])
                           + (['--require-clock-sync'] if clock_sync else [])
                           # [T-A] central_net(시계 수신부 쌍)의 --clock-reprove-hold-s와 같은 값을 준다. 0=이전 동작.
                           + (['--clock-reprove-hold-s', get('clock_reprove_hold_s')]
                              if float(get('clock_reprove_hold_s')) != 0 else [])
                           # [Claude-05 A4] D6-HOOK-1: central_local도 배포 프로파일 검사를 받는다(게이트와 같은 이름).
                           + ['--deploy-profile', safety.name], output='screen')
    gate_params = {'use_sim_time': str(sim).lower(), 'safety_profile': safety.name, 'map_mode': 'saved' if saved else 'live',
                   'map_id': get('map_id'), 'map_version': get('map_version'),
                   'log_path': str(run_dir / 'gate_log.jsonl'), 'save_dir': str(run_dir / 'maps'),
                   'stationary_odom_topic': get('stationary_odom_topic')}
    gate_cmd = py + [str(CAND / 'gate/goal_gate_node.py'), '--ros-args']
    for k, v in gate_params.items():
        if v != '':
            gate_cmd += ['-p', f'{k}:={v}']
    gate = ExecuteProcess(cmd=gate_cmd, output='screen')
    actions += [local, gate] + bridge
    # [Depth] Central 점군(/camera/depth/points)에서 바닥을 뺀 장애물 점을 낸다(기존 limo_depth_obstacles 필터 재사용).
    #   출력 /depth_obstacles/points(표시)·/depth_obstacles/clearing_points(지우기)는 Depth 레이어와 지도 합성이 읽는다.
    #   Safety Gate·속도·승인 경로에는 연결하지 않는다(LIMO의 자체 필터와 별개). 필터가 죽어도 다른 프로세스를 닫지 않는다.
    #   point_stride 4는 기존 실차 launch 값. data_timeout 기본 0.38 s는 필터의 기존 값이며 측정 전에는 늘리지 않는다.
    if depth_obstacles == 'true':
        rate, timeout = float(get('depth_obstacles_hz')), float(get('depth_obstacles_timeout_s'))
        if not 1.0 <= rate <= 15.0 or not 0.2 <= timeout <= 1.0:
            raise ValueError('depth_obstacles_hz 1~15, depth_obstacles_timeout_s 0.2~1.0: %r %r' % (rate, timeout))
        actions.append(Node(package='limo_depth_obstacles', executable='depth_obstacle_filter_node', name='depth_obstacle_filter',
                            parameters=[{'use_sim_time': sim, 'input_topic': '/camera/depth/points', 'height_frame': 'base_footprint',
                                         'processing_hz': rate, 'data_timeout_sec': timeout, 'point_stride': 4}], output='screen'))
    # [Claude-05 지도 체크포인트 A안] 선택 기능(기본 끔 = 이전과 같은 그래프). 감시 가드에 넣지 않는다: 저장 노드가 죽어도
    # 맵핑·주행 판정은 바뀌지 않고, 그래프가 닫히면 저장 노드도 launch와 함께 끝난다. 속도·승인 경로에 연결되지 않는다.
    checkpoint = get('checkpoint')
    if checkpoint not in ('true', 'false'):
        raise ValueError('checkpoint는 true/false만 받는다: %r' % checkpoint)
    if checkpoint == 'false' and (get('checkpoint_dir') or get('checkpoint_period_s') != '30'):
        raise ValueError('checkpoint_dir·checkpoint_period_s는 checkpoint:=true에서만 씁니다(조용히 무시하지 않음)')
    if checkpoint == 'true':
        if saved:
            raise ValueError('저장 지도 모드에서는 지도 체크포인트를 쓰지 않습니다')
        period = float(get('checkpoint_period_s'))
        if not period >= 5.0:
            raise ValueError('checkpoint_period_s는 5 s 이상: %r' % period)
        # 기본 위치는 이번 실행 폴더(그래프가 죽어도 남는 디스크). 실행을 넘어 보존하려면 checkpoint_dir을 지정한다.
        ckpt_dir = Path(get('checkpoint_dir') or str(run_dir / 'checkpoints')).resolve()
        actions.append(ExecuteProcess(cmd=py + [str(CAND / 'central/map_checkpoint_node.py'), '--ros-args',
                                                '-p', f'use_sim_time:={str(sim).lower()}', '-p', f'checkpoint_dir:={ckpt_dir}',
                                                '-p', f'period_s:={period}'], output='screen'))
    if get('nav2') == 'true':
        remaps = [SetRemap(src='cmd_vel_smoothed', dst='/central/cmd_vel'),
                  SetRemap(src='behavior_server:cmd_vel', dst='/cmd_vel_nav'),
                  SetRemap(src='odom', dst='/odom_nav2'), SetRemap(src='/odom', dst='/odom_nav2'),
                  SetRemap(src='goal_pose', dst='/d5/disabled/goal_pose')]
        for leaf in LEAVES:
            remaps.append(SetRemap(src=f'navigate_to_pose/_action/{leaf}', dst=f'/d5/nav2/navigate_to_pose/_action/{leaf}'))
            remaps.append(SetRemap(src=f'navigate_through_poses/_action/{leaf}',
                                   dst=f'/d5/disabled/navigate_through_poses/_action/{leaf}'))
        nav2_group = GroupAction(actions=remaps + [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
            launch_arguments={'use_sim_time': str(sim).lower(), 'autostart': 'true', 'params_file': str(nav_file)}.items())])
        # [V3b 2026-11-30] Nav2는 odom→base_footprint TF가 실제로 들어온 뒤에만 띄운다(활성화 도중 종료 abort의 원인 상태 제거).
        # 대기 프로세스가 0으로 끝날 때만 포함한다. 종료 신호로 끝나면(1) Nav2를 띄우지 않는다. 수명 정책에서는 'other'(다른 것을 닫지 않음).
        tf_ready = run_dir / 'nav2_tf_ready'          # [V3c] 준비 여부는 파일로(대기 프로세스 종료값은 늘 0)
        waiter = ExecuteProcess(cmd=py + [str(HERE / 'wait_for_tf.py'), 'odom', 'base_footprint', str(tf_ready),
                                          '--use-sim-time', str(sim).lower()], output='screen')
        actions += [waiter, RegisterEventHandler(OnProcessExit(
            target_action=waiter, on_exit=lambda event, context: [nav2_group] if tf_ready.is_file() else []))]
    guards = [local, gate] + bridge
    # [Claude-05 A1] Frontier 구현 선택. 기본 stock = 이전과 같은 explore_lite 패키지 노드(동작 불변).
    frontier = get('frontier')
    if frontier not in FRONTIER_CHOICES:
        raise ValueError('frontier는 %s 중 하나: %r' % ('|'.join(FRONTIER_CHOICES), frontier))
    if frontier != 'stock' and get('explore') != 'true':
        raise ValueError('frontier:=%s는 explore:=true에서만 의미가 있습니다(조용히 무시하지 않음)' % frontier)
    if frontier == 'stock' and (get('frontier_executable') or get('frontier_sha256')):
        raise ValueError('frontier_executable·frontier_sha256은 frontier:=p1에서만 씁니다')
    if get('explore') == 'true':
        if saved:
            raise ValueError('저장 지도 모드에서는 Frontier를 쓰지 않습니다')
        # 두 구현 모두 같은 Action 이름(목표 게이트의 Frontier 서버)으로만 목표를 보낸다.
        remappings = [(f'navigate_to_pose/_action/{leaf}', f'/d5/gate/frontier/navigate_to_pose/_action/{leaf}')
                      for leaf in LEAVES]
        explore_params = str(config / 'integrated_explore_params.yaml')
        if get('depth_obstacles') == 'true':
            # [Claude-05 12-01 후보 s5] Depth 구성의 전역 costmap은 고정 창(40 m)이라 대부분 미지다. 탐색기는 SLAM 지도(/map)를
            # 읽게 분리한다(목표 게이트의 접근점 검사는 그대로 전역 costmap을 쓴다). 안전 값은 바꾸지 않는다.
            values = yaml.safe_load(Path(explore_params).read_text())
            values['explore_node']['ros__parameters'].update(costmap_topic='/map', costmap_updates_topic='/map_updates')
            explore_params = str(run_dir / 'd5_explore_params.yaml')
            with open(explore_params, 'x') as f:
                yaml.safe_dump(values, f)
        if frontier == 'p1':
            explore = p1_frontier_process({k: get(k) for k in ('frontier_executable', 'frontier_sha256')},
                                          sim, explore_params, remappings, run_dir, real_field=p1_real == 'true')
        else:
            explore = Node(package='explore_lite', executable='explore', name='explore_node', output='screen',
                           parameters=[explore_params, {'use_sim_time': sim}], remappings=remappings)
        actions.append(explore)
        guards.append(explore)              # Frontier가 죽으면 그래프 전체를 닫는다(기존 정책 유지)
    # [V3 구조 정리] 이전: guards의 하나가 종료되면 Shutdown → SLAM·지도를 포함한 Central 그래프 전체 종료.
    # 지금: lifecycle_policy 규칙 — 주행 묶음(게이트·Nav2·브리지·Frontier) 또는 주행 전제(ingress·tf_audit·SLAM/AMCL·central_local)가
    # 종료되면 주행 묶음만 종료하고 인지·맵핑·기록은 남긴다. guards 목록은 기록용으로만 남긴다.
    del guards
    frontier_exe = get('frontier_executable') if frontier == 'p1' else ''
    return lifecycle_policy.handlers(frontier_exe) + actions


def generate_launch_description():
    defaults = {'mode': 'gazebo_distributed', 'nav2': 'true', 'explore': 'false', 'plan_only': 'false', 'run_dir': '', 'ipc': '',
                'scan_core': '', 'capstone_config': '', 'tf_audit_executable': '', 'depth': 'false', 'decoder_executable': '',
                'map_yaml': '', 'map_id': '', 'map_version': '', 'require_safety_status': '', 'nav_profile': 'base',
                'amcl_params': '', 'supervision': '', 'clock_sync': '', 'safety_profile': 'real_drive',
                'frontier': 'stock', 'frontier_executable': '', 'frontier_sha256': '',
                'rpp_collision_check': '', 'p1_real_field': 'false',
                'checkpoint': 'false', 'checkpoint_period_s': '30', 'checkpoint_dir': '', 'clock_reprove_hold_s': '0',
                'stationary_odom_topic': '/odom_nav2',
                'depth_obstacles': 'false', 'depth_obstacles_hz': '5.0', 'depth_obstacles_timeout_s': '0.38'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=setup)])
