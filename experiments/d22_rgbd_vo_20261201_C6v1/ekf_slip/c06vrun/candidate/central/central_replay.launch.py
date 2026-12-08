"""D3 전용 Central 프로파일. 구동기, controller, velocity smoother 및 command bridge를 구성하지 않는다."""
import json
import os
from pathlib import Path
import socket
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

HERE = Path(__file__).resolve().parent
# Central-local 실험에만 허용하는 XML이다. D2의 Tailscale UDP XML은 이 목록에 넣지 않는다.
APPROVED_DDS_PROFILES = ('fastdds_loopback.xml', 'fastdds_shm_local.xml', 'fastdds_shm_only.xml')


def require_isolation():
    interfaces = {line.split(':')[0].strip() for line in Path('/proc/net/dev').read_text().splitlines()[2:]}
    xml = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE')
    if (interfaces != {'lo'} or os.environ.get('ROS_LOCALHOST_ONLY') != '0'
            or os.environ.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'
            or xml not in {str(HERE / name) for name in APPROVED_DDS_PROFILES}):
        raise RuntimeError('격리 netns 및 D3 전용 Fast DDS 프로파일이 필요합니다')
    if Path(xml).name.startswith('fastdds_shm_'):
        # netns만으로는 SHM이 격리되지 않는다. runner가 마운트한 전용 tmpfs를 확인한다.
        mounts = (line.split(' - ', 1) for line in Path('/proc/self/mountinfo').read_text().splitlines())
        if not any(left.split()[4] == '/dev/shm' and right.split()[:2] == ['tmpfs', 'd3-local-shm']
                   for left, right in mounts):
            raise RuntimeError('D3_SHM_INIT_FAILED: Central-local SHM에는 D3 전용 /dev/shm 마운트가 필요합니다')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1', 0))


def frontier_action_remaps(client_name, preview_name):
    """[D3-R-02 수정] ROS 2 액션 이름은 단일 토픽이 아니라 5개의 하부 이름으로 풀린다:
    서비스 3개(_action/send_goal, _action/get_result, _action/cancel_goal)와 토픽 2개(_action/feedback, _action/status).
    Humble의 rcl_action은 액션 *이름* 자체에 대한 remap 규칙을 하부 이름에 적용하지 않아서,
    ('navigate_to_pose', '/d3/preview/…') 한 줄 remap은 아무 효과가 없었다(관측: explore_lite가 여전히 /navigate_to_pose 클라이언트).
    그래서 하부 5개 이름을 각각 remap한다. 목적은 Frontier 후보를 실제 Nav2 /navigate_to_pose 서버(있다면)와 분리된
    '미리보기' 이름으로 보내는 것이다."""
    return [(f'{client_name}/_action/{leaf}', f'{preview_name}/_action/{leaf}')
            for leaf in ('send_goal', 'get_result', 'cancel_goal', 'feedback', 'status')]


def setup(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    mode = get('mode')
    cfg = yaml.safe_load((HERE / 'central_remaps.yaml').read_text())
    profile = cfg['profiles'][mode]
    sim = profile['sim_time']
    owner = profile['map_owner']
    saved_map = get('map_yaml')
    # D5 변경: planner:=external이면 이 launch는 planner_server를 만들지 않는다(D5 launch의 Nav2가 소유 — 이름 중복 방지).
    planner = get('planner') != 'external' and (mode != 'offline_replay' or get('planner') == 'true')
    frontier = get('frontier') == 'true'
    memory = get('fixed2') == 'true'
    decoder = get('decoder_executable')
    variant = get('fixed2_variant')
    depth = (get('depth') == 'true' or bool(decoder) or (memory and variant == 'v3')
             or (bool(get('replay_bag')) and get('replay_stream') == 'depth'))
    bag = get('replay_bag')
    if bag and mode != 'offline_replay':
        raise ValueError('bag은 Offline Replay 프로파일에서만 사용합니다')
    if bag and not Path(bag).is_dir():
        raise ValueError('replay_bag은 SQLite bag 디렉터리여야 합니다')
    if owner == 'amcl' and frontier:
        raise ValueError('저장 지도 모드에서 Frontier는 사용하지 않습니다')
    if frontier and not planner:
        raise ValueError('Frontier preview에는 planner costmap이 필요합니다')
    if owner == 'amcl' and not Path(saved_map).is_file():
        raise ValueError('저장 지도 프로파일에는 로컬 map_yaml이 필요합니다')
    config = Path(get('capstone_config'))
    normalizer = Path(get('scan_core'))
    if not normalizer.is_file():
        raise ValueError('현장 scan_normalizer_core.py의 읽기 전용 경로가 필요합니다')
    slam = yaml.safe_load((config / 'integrated_slam_params.yaml').read_text())
    nav = yaml.safe_load((config / 'integrated_nav2_lidar_only_slow_params.yaml').read_text())
    slam['slam_toolbox']['ros__parameters']['scan_topic'] = cfg['outputs']['scan_slam']
    costmap = nav['global_costmap']['global_costmap']['ros__parameters']
    # Nav2 장애물 원본 /scan과 SLAM 정규화 /scan_slam을 의도적으로 분리한다.
    assert costmap['obstacle_layer']['observation_sources'] == 'scan'
    assert costmap['obstacle_layer']['scan']['topic'] == cfg['outputs']['scan_raw']
    assert nav['planner_server']['ros__parameters']['GridBased']['use_astar'] is True
    summary = {'mode': mode, 'use_sim_time': sim, 'map_to_odom': owner,
               'odom_to_base_footprint': 'Edge relay → d3_ingress', 'slam_scan': cfg['outputs']['scan_slam'],
               'obstacle_scan': cfg['outputs']['scan_raw'], 'planner_only': planner,
               'frontier_preview': frontier, 'fixed2_observer': memory, 'ldc1_decoder': bool(decoder),
               'bag_feeder': bool(bag), 'depth_required': depth, 'motion_egress': False}
    if get('ekf') == 'true':
        summary.update(odom_to_base_footprint='Central EKF → d3_ingress', ekf_inputs=get('ekf_inputs'))
    if get('plan_only') == 'true':
        print(json.dumps(summary, ensure_ascii=False), flush=True)
        return []
    require_isolation()
    xml = Path(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']).name
    if depth and xml not in {'fastdds_shm_local.xml', 'fastdds_shm_only.xml'}:
        raise RuntimeError('DEPTH_TRANSPORT_BLOCKED: Depth에는 사설 SHM이 필요합니다')
    if memory and variant not in ('orig', 'v3'):
        raise ValueError('fixed2_variant는 orig 또는 v3여야 합니다')
    if memory and variant != 'v3' and Path(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']).name.startswith('fastdds_shm_'):
        # 원본 Fixed2에 원시 프레임 전량을 주면 포화(CPU 99%·BLOCKING)하고, 장애물 대역 필터 없이 바닥·벽이 장애물로 기억된다.
        # [D3 안정화 후보] 해제 조건: fixed2_variant=v3 — 기존 Depth 필터(marking/clearing 분리 출력) + V3 Fixed2(유효 반환 기반 clearing, 최신 프레임 슬롯·처리량 제한).
        raise RuntimeError('SHM과 원본 Fixed2의 동시 실행은 허용하지 않습니다(fixed2_variant:=v3 + Depth 필터 필요)')
    if memory and variant == 'v3' and (not get('depth_filter_source') or not get('depth_filter_pythonpath')):
        raise ValueError('fixed2_variant=v3는 기존 Depth 필터 소스 경로(depth_filter_source, depth_filter_pythonpath)가 필요합니다')
    run = Path(get('run_dir')).resolve(strict=True)
    allowed = (HERE / 'runs').resolve(strict=True)
    if run.parent != allowed:
        raise ValueError('D3 runs 바로 아래의 전용 실행 경로가 필요합니다')
    with (run / 'profile.json').open('x') as handle:
        json.dump(summary, handle, ensure_ascii=False, indent=2)
    slam_file, nav_file = run / 'slam.yaml', run / 'nav.yaml'
    for path, values in ((slam_file, slam), (nav_file, nav)):
        with path.open('x') as handle:
            yaml.safe_dump(values, handle)
    clock = {'use_sim_time': sim}
    # [EKF 후보] ekf:=false(기본)면 이전과 같다. true면 ingress가 EKF 출력으로 /odom_nav2·TF를 내고, 어댑터·ekf_node를 띄운다.
    ekf, ekf_inputs = get('ekf'), get('ekf_inputs')
    if ekf not in ('true', 'false') or ekf_inputs not in ('full', 'icp', 'adaptive'):
        raise ValueError('ekf는 true/false, ekf_inputs는 full/icp/adaptive')
    ekf = ekf == 'true'
    ingress = ExecuteProcess(cmd=[sys.executable, '-s', '-B', str(HERE / 'central_ingress.py'),
                                  '--mode', mode, '--scan-core', str(normalizer), *(['--ekf'] if ekf else []), '--ros-args',
                                  '-p', f'use_sim_time:={str(sim).lower()}',
                                  '-p', f'enable_depth:={str(depth).lower()}'], output='screen')
    audit = Path(get('tf_audit_executable')).resolve(strict=True)
    if not audit.is_file() or not os.access(audit, os.X_OK):
        raise ValueError('D3 tf_audit 실행 파일을 명시해야 합니다')
    actions = [ingress, ExecuteProcess(cmd=[str(audit), '--ros-args', '-p', f'map_owner:={owner}'])]
    if ekf:
        actions.append(ExecuteProcess(cmd=[sys.executable, '-s', '-B', str(HERE / 'ekf_input_adapter.py'), '--inputs', ekf_inputs,
                                           '--ros-args', '-p', f'use_sim_time:={str(sim).lower()}'], output='screen'))
        actions.append(Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                            parameters=[str(HERE / f'ekf_{ekf_inputs}.yaml'), clock],
                            remappings=[('odometry/filtered', '/d5/ekf/odom')], output='screen'))

    if depth:
        # 별도 참가자가 실패하면 기존 OnProcessExit 가드가 Central 그래프를 닫는다.
        actions.append(ExecuteProcess(cmd=[sys.executable, '-s', '-B', str(HERE / 'depth_delivery.py')],
                                      output='screen'))
    if decoder:
        # D1의 LDC1 복원 프로세스만 선택적으로 재사용한다. CameraInfo는 Edge가 따로 전달한다.
        actions.append(ExecuteProcess(cmd=[str(Path(decoder).resolve(strict=True)), '--ros-args',
                                           '-p', 'mode:=decompress', '-p', 'max_width:=640',
                                           '-p', 'max_height:=400', '-p', 'max_raw_bytes:=512000',
                                           '-r', 'depth/ldc:=/d3/edge/depth/ldc',
                                           '-r', f'depth/image_restored:={cfg["inputs"]["depth"]}',
                                           '-r', 'status_json:=/d3/central/decoder_status']))
    managed = []
    if owner == 'slam_toolbox':
        actions.append(Node(package='slam_toolbox', executable='async_slam_toolbox_node', name=owner,
                            parameters=[str(slam_file), clock], output='screen'))
    else:
        # D5 변경(선택): 'name=value,...' 형식의 AMCL 덮어쓰기(진단 A/B용, 실행마다 launch 인자로 기록된다).
        # 값은 YAML 규칙으로 해석해 정수·실수·불리언 형식을 지킨다(rclcpp는 형식이 다르면 선언을 거부한다).
        # 비어 있으면 목록에 아무것도 더하지 않아 원본과 같다(빈 dict는 매개변수 파일로 넘기지 않는다).
        extra = {k: yaml.safe_load(v) for k, v in (item.split('=', 1) for item in get('amcl_params').split(',') if item)}
        amcl_extra = [extra] if extra else []
        actions.extend([
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[clock, {'yaml_filename': saved_map}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl',
                 parameters=[str(nav_file), clock, {'scan_topic': cfg['outputs']['scan_raw'],
                              'tf_broadcast': True, 'base_frame_id': 'base_footprint'}, *amcl_extra]),
        ])
        managed.extend(['map_server', 'amcl'])
    if planner:
        # 플래너만 실행한다. FollowPath 실행기나 실제 NavigateToPose 액션 서버는 이 MVP에 없다.
        actions.append(Node(package='nav2_planner', executable='planner_server', name='planner_server',
                            parameters=[str(nav_file), clock]))
        managed.append('planner_server')
    if managed:
        actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                            name='d3_lifecycle', parameters=[clock, {'autostart': True, 'node_names': managed}]))
    if frontier:
        actions.append(Node(package='explore_lite', executable='explore', name='explore_node',
                            parameters=[str(config / 'integrated_explore_params.yaml'), clock],
                            remappings=[*frontier_action_remaps('navigate_to_pose', '/d3/preview/navigate_to_pose'),
                                        ('explore/status', '/d3/preview/explore/status')]))
    if memory and variant == 'v3':
        fixed2 = HERE / 'obstacle_memory_node_v3.py'
        # 별도 경로로 원본을 넘겨 V3 제한을 우회하지 못하도록 번들 V3를 사용한다.
        # [입력 의미 분리] 기존 Depth 필터(수정 없이 재사용)가 같은 stamp·frame으로 두 점군을 낸다:
        #   /depth_obstacles/points          = marking(장애물 높이 대역 점, 점유 증거)
        #   /depth_obstacles/clearing_points = clearing(유효 반환 전체, 자유 증거의 '지지'). 유효 반환이 없는 방향·버려진 프레임은 자유 증거가 아니다.
        # 필터의 입력은 Central 점군(/camera/depth/points), 높이 기준 프레임은 base_footprint이다.
        dfs, dfp = Path(get('depth_filter_source')).resolve(strict=True), Path(get('depth_filter_pythonpath')).resolve(strict=True)
        code = ('import runpy,sys; sys.path.insert(0,%r); sys.argv[0]="depth_obstacle_filter_node"; runpy.run_path(%r, run_name="__main__")' % (str(dfp), str(dfs)))
        actions.append(ExecuteProcess(cmd=[sys.executable, '-s', '-B', '-c', code, '--ros-args', '-p', f'use_sim_time:={str(sim).lower()}',
                                           '-p', f'input_topic:={cfg["outputs"]["cloud"]}', '-p', 'processing_hz:=10.0']))
        actions.append(ExecuteProcess(cmd=[sys.executable, '-s', '-B', str(fixed2), '--ros-args',
                                           '-p', f'use_sim_time:={str(sim).lower()}',
                                           '-p', f'scan_topic:={cfg["outputs"]["scan_slam"]}',
                                           '-p', 'depth_topic:=/depth_obstacles/points', '-p', 'clearing_topic:=/depth_obstacles/clearing_points',
                                           '-p', 'max_depth_hz:=5.0', '-p', 'output_topic:=/d3/preview/memory_points',
                                           '-p', 'status_topic:=/d3/preview/memory_status']))
    elif memory:
        fixed2 = Path(get('fixed2_source')).resolve(strict=True)
        # 기존 Fixed2는 점 누락이 free 판정에 영향을 준다. 실험의 원시 입력 의미를 유지한다.
        actions.append(ExecuteProcess(cmd=[sys.executable, '-s', '-B', str(fixed2), '--ros-args',
                                           '-p', f'use_sim_time:={str(sim).lower()}',
                                           '-p', f'scan_topic:={cfg["outputs"]["scan_slam"]}',
                                           '-p', f'depth_topic:={cfg["outputs"]["cloud"]}',
                                           '-p', 'output_topic:=/d3/preview/memory_points',
                                           '-p', 'status_topic:=/d3/preview/memory_status']))
    if bag:
        actions.append(ExecuteProcess(cmd=[sys.executable, '-s', '-B', str(HERE / 'replay_feed.py'),
                                           str(Path(bag).resolve()), '--stream', get('replay_stream')],
                                      output='screen'))
    # [V3] guard_policy=none: 상위 launch(d5_central)가 수명 정책(launch/lifecycle_policy.py)을 맡는다. 기본 graph는 기존 동작
    # (단독 D3 재생·시험용): 세션/권한 상실 시 ingress 종료가 전체 그래프 종료로 이어진다.
    if get('guard_policy') == 'none':
        return actions
    if get('guard_policy') != 'graph':
        raise ValueError('guard_policy는 graph 또는 none')
    guards = [RegisterEventHandler(OnProcessExit(target_action=process,
              on_exit=[EmitEvent(event=Shutdown(reason='D3 구성요소 종료, 이전 그래프 폐기'))])) for process in actions]
    return guards + actions


def generate_launch_description():
    defaults = {'ekf': 'false', 'ekf_inputs': 'full', 'guard_policy': 'graph', 'amcl_params': '', 'mode': 'offline_replay', 'plan_only': 'false', 'planner': 'false', 'frontier': 'false',
                'fixed2': 'false', 'depth': 'false', 'map_yaml': '', 'run_dir': '', 'scan_core': '', 'capstone_config': '',
                'fixed2_source': '', 'fixed2_variant': 'orig', 'depth_filter_source': '', 'depth_filter_pythonpath': '', 'decoder_executable': '', 'tf_audit_executable': '', 'replay_bag': '', 'replay_stream': 'mapping'}
    args = [DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()]
    return LaunchDescription([*args, OpaqueFunction(function=setup)])
