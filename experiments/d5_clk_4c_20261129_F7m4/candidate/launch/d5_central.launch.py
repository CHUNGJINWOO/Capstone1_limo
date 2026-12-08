"""D5 Central 그래프: D3 최종본(수신·Fence·TF 감시·SLAM 또는 AMCL) + Nav2 + 로컬 IPC + 목표 게이트 + (선택) explore_lite.

실행 환경: candidate/central/run_isolated.sh(D3 runner, 무수정)로만 실행한다 — lo-only netns, 필요 시 사설 /dev/shm, D3 전용 XML.
명령 경로: Nav2 controller → velocity_smoother → /central/cmd_vel → central_local → (IPC) → central_net CommandBinder → CmdEnvelope →
          Edge Gate. 이 그래프에는 /cmd_vel·/cmd_vel_raw·/fleet/nav_cmd_vel 발행자가 없다.
목표 경로: 웹/Fleet → /d5/goal/request, explore_lite → /d5/gate/frontier/navigate_to_pose → 목표 게이트 → /d5/nav2/navigate_to_pose.
          Nav2의 공개 이름(/navigate_to_pose, /navigate_through_poses, /goal_pose)은 비공개·무효 이름으로 바꾼다.
재사용(무수정): nav2_bringup navigation_launch.py, 기존 integrated_nav2_lidar_only_slow_params.yaml(NavFn A*), explore_lite 설정.
실패 정책: D3 구성요소·D5 프로세스가 하나라도 끝나면 전체 그래프를 닫는다. 재시작은 새 central_session(이전 목표 무효)이다.
"""
import os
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
LEAVES = ('send_goal', 'get_result', 'cancel_goal', 'feedback', 'status')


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
    d3_args = {'mode': mode, 'planner': 'external', 'frontier': 'false', 'scan_core': get('scan_core'),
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
                           + (['--require-clock-sync'] if clock_sync else []), output='screen')
    gate_params = {'use_sim_time': str(sim).lower(), 'safety_profile': safety.name, 'map_mode': 'saved' if saved else 'live',
                   'map_id': get('map_id'), 'map_version': get('map_version'),
                   'log_path': str(run_dir / 'gate_log.jsonl'), 'save_dir': str(run_dir / 'maps')}
    gate_cmd = py + [str(CAND / 'gate/goal_gate_node.py'), '--ros-args']
    for k, v in gate_params.items():
        if v != '':
            gate_cmd += ['-p', f'{k}:={v}']
    gate = ExecuteProcess(cmd=gate_cmd, output='screen')
    actions += [local, gate] + bridge
    if get('nav2') == 'true':
        remaps = [SetRemap(src='cmd_vel_smoothed', dst='/central/cmd_vel'),
                  SetRemap(src='behavior_server:cmd_vel', dst='/cmd_vel_nav'),
                  SetRemap(src='odom', dst='/odom_nav2'), SetRemap(src='/odom', dst='/odom_nav2'),
                  SetRemap(src='goal_pose', dst='/d5/disabled/goal_pose')]
        for leaf in LEAVES:
            remaps.append(SetRemap(src=f'navigate_to_pose/_action/{leaf}', dst=f'/d5/nav2/navigate_to_pose/_action/{leaf}'))
            remaps.append(SetRemap(src=f'navigate_through_poses/_action/{leaf}',
                                   dst=f'/d5/disabled/navigate_through_poses/_action/{leaf}'))
        actions.append(GroupAction(actions=remaps + [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
            launch_arguments={'use_sim_time': str(sim).lower(), 'autostart': 'true', 'params_file': str(nav_file)}.items())]))
    guards = [local, gate] + bridge
    if get('explore') == 'true':
        if saved:
            raise ValueError('저장 지도 모드에서는 Frontier를 쓰지 않습니다')
        explore = Node(package='explore_lite', executable='explore', name='explore_node', output='screen',
                       parameters=[str(config / 'integrated_explore_params.yaml'), {'use_sim_time': sim}],
                       remappings=[(f'navigate_to_pose/_action/{leaf}', f'/d5/gate/frontier/navigate_to_pose/_action/{leaf}')
                                   for leaf in LEAVES])
        actions.append(explore)
        guards.append(explore)
    handlers = [RegisterEventHandler(OnProcessExit(target_action=p, on_exit=[EmitEvent(event=Shutdown(
        reason='D5 구성요소 종료, 그래프 폐기'))])) for p in guards]
    return handlers + actions


def generate_launch_description():
    defaults = {'mode': 'gazebo_distributed', 'nav2': 'true', 'explore': 'false', 'plan_only': 'false', 'run_dir': '', 'ipc': '',
                'scan_core': '', 'capstone_config': '', 'tf_audit_executable': '', 'depth': 'false', 'decoder_executable': '',
                'map_yaml': '', 'map_id': '', 'map_version': '', 'require_safety_status': '', 'nav_profile': 'base',
                'amcl_params': '', 'supervision': '', 'clock_sync': '', 'safety_profile': 'real_drive'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=setup)])
