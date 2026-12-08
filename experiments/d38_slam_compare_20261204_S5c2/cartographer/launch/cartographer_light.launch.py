"""[d38 후보, 2026-12-04] 경량 온보드 스택에서 SLAM Toolbox 대신 Cartographer 2D 를 쓰는 별도 프로파일. 실차 미검증.

배포 묶음(afternoon_1202_1530)의 launch/light_mapping.launch.py 를 '읽어서' 같은 동작 목록을 만들고 필요한 것만 고른다.
묶음 파일은 바꾸지 않는다. 모터 출력 선택지(start_base, allow_motor_drive, operator_note, require_authority …)와 안전 노드는
묶음 코드를 그대로 지난다.

  profile:=map_only (기본) 센서(YDLidar·URDF)·정적 TF·(start_base 면 guarded limo_base)·EKF 입력 관문·EKF·Cartographer·지도.
                          Nav2·안전 노드·회전 필터·카메라·ICP 를 띄우지 않는다. 속도 명령 발행자가 없다. 모터 구동 인자는 거부한다.
  profile:=nav            묶음의 전체 구성에서 slam_toolbox 와 /scan_slam 정규화만 빼고 Cartographer 를 넣는다(탐색·Nav2 연결용, 미검증).

map->odom 발행자는 cartographer_node 하나다(odom->base_footprint 는 EKF). /map 발행자는 carto_map_adapter 하나다.

학습 메모: 묶음 launch 의 동작을 실행 파일 이름으로 골라내므로, 묶음이 바뀌어 개수가 맞지 않으면 조용히 넘어가지 않고 실패한다.
"""
import importlib.util
import os
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CARTO_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))


def load_light(root):
    path = os.path.join(root, 'launch', 'light_mapping.launch.py')
    if not os.path.isfile(path):
        raise RuntimeError('경량 배포 묶음 경로가 틀립니다(light_root:=… 또는 환경변수 LIGHT_ROOT): ' + path)
    sys.dont_write_bytecode = True          # 해시로 고정된 묶음 폴더에 __pycache__ 를 만들지 않는다
    spec = importlib.util.spec_from_file_location('light_mapping_bundle', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def cmd_text(action):
    """ExecuteProcess 의 명령줄에서 고정 문자열만 이어 붙인다(실행 전 식별용)."""
    if not isinstance(action, ExecuteProcess) or isinstance(action, Node):
        return ''
    return ' '.join(''.join(getattr(s, 'text', '') for s in part) for part in action.cmd)


def executable(action):
    return action.node_executable if isinstance(action, Node) else ''


def exactly_one(actions, test, label):
    found = [a for a in actions if test(a)]
    if len(found) != 1:
        raise RuntimeError('묶음 launch 에서 %s 이(가) %d개입니다(1개여야 함). 묶음 판이 달라졌는지 확인하세요' % (label, len(found)))
    return found[0]


def setup(context):
    g = lambda k: LaunchConfiguration(k).perform(context)
    profile = g('profile')
    if profile not in ('map_only', 'nav'):
        raise RuntimeError('profile 은 map_only 또는 nav')
    if g('stack') != 'full':
        raise RuntimeError('Cartographer 프로파일은 stack:=full 만(센서만 점검은 묶음의 run_light.sh … sensors)')
    if profile == 'map_only':
        if g('allow_motor_drive') == 'true':
            raise RuntimeError('profile:=map_only 에는 속도 명령 경로(Nav2·안전 노드)가 없습니다. allow_motor_drive 를 쓰지 않습니다')
        context.launch_configurations['camera'] = 'false'
        context.launch_configurations['icp'] = 'false'
    root = g('light_root')
    light = load_light(root)
    base = light.setup(context)

    is_slam = lambda a: executable(a) == 'async_slam_toolbox_node'
    is_norm = lambda a: 'limo_scan_normalizer.scan_normalizer_node' in cmd_text(a)
    is_ekf = lambda a: executable(a) == 'ekf_node'
    is_gate = lambda a: 'ekf_input_gate_node.py' in cmd_text(a)
    slam = exactly_one(base, is_slam, 'slam_toolbox')
    norm = exactly_one(base, is_norm, 'scan_normalizer')
    ekf = exactly_one(base, is_ekf, 'ekf_node')
    gate = exactly_one(base, is_gate, 'ekf_input_gate')
    if profile == 'nav':
        actions = [a for a in base if a is not slam and a is not norm]
    else:
        # 허용 목록: 센서·limo_base include, 정적 TF, EKF 관문, EKF 만. 나머지(Nav2·안전·회전 필터 등)는 넣지 않는다.
        actions = [a for a in base if isinstance(a, IncludeLaunchDescription) or executable(a) == 'static_transform_publisher' or a is ekf or a is gate]

    sim = g('use_sim_time') == 'true'
    use_sim = {'use_sim_time': sim}
    lua = g('carto_lua')
    cfg_dir = os.path.join(CARTO_ROOT, 'config')
    if not os.path.isfile(os.path.join(cfg_dir, lua + '.lua')):
        raise RuntimeError('설정 없음: ' + lua)
    carto_args = ['-configuration_directory', cfg_dir, '-configuration_basename', lua + '.lua']
    if g('save_state'):
        carto_args += ['-save_state_filename', g('save_state')]      # 정상 종료(SIGINT) 때 최종 최적화 뒤 pbstream 저장
    carto = Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node', output='screen', parameters=[use_sim],
                 arguments=carto_args, remappings=[('scan', g('scan_topic')), ('odom', '/odometry/filtered'), ('imu', '/imu')])
    adapter_on = g('map_adapter') == 'true'
    # 어댑터는 지도 header 를 그대로 넘기므로 시계가 필요 없다(use_sim_time 을 주면 /clock 100 Hz 구독만으로 파이썬 CPU 를 쓴다).
    grid = Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node', name='cartographer_occupancy_grid_node', output='screen',
                parameters=[use_sim], arguments=['-resolution', '0.05', '-publish_period_sec', g('map_period')],
                remappings=[('map', '/map_carto')] if adapter_on else [])
    actions += [carto, grid]
    # cartographer 가 죽으면 map->odom 이 끊긴다. 되살리면 빈 지도로 조용히 다시 시작하므로 되살리지 않고 전체를 끈다.
    actions.append(RegisterEventHandler(OnProcessExit(target_action=carto, on_exit=[EmitEvent(event=Shutdown(reason='cartographer_node exited'))])))
    if adapter_on:
        actions.append(ExecuteProcess(cmd=['python3', '-s', '-B', os.path.join(CARTO_ROOT, 'field', 'carto_map_adapter.py'), '--ros-args',
                                           '-p', 'occupied_min:=' + g('occupied_min'), '-p', 'free_max:=' + g('free_max')], output='screen'))
    elif profile == 'nav':
        raise RuntimeError('profile:=nav 는 map_adapter:=true 가 필요합니다(Nav2 StaticLayer 는 확률 지도의 벽을 빈 곳으로 읽습니다)')
    actions.append(LogInfo(msg='CARTO profile=%s lua=%s map->odom=cartographer_node /map=%s' % (profile, lua, 'carto_map_adapter' if adapter_on else 'occupancy_grid_node')))
    return actions


def generate_launch_description():
    mine = [('light_root', os.environ.get('LIGHT_ROOT', '')), ('profile', 'map_only'), ('carto_lua', 'limo_2d_odom_imu_sync'), ('scan_topic', '/scan'),
            ('map_adapter', 'true'), ('occupied_min', '55'), ('free_max', '49'), ('map_period', '1.0'), ('save_state', '')]
    declared = [DeclareLaunchArgument(k, default_value=v) for k, v in mine]

    def with_bundle(context):
        root = LaunchConfiguration('light_root').perform(context)
        # 묶음의 인자 선언을 그대로 가져온다(기본값·이름을 여기 복사하지 않는다). 마지막 OpaqueFunction(묶음 setup)은 위 setup 에서 직접 부른다.
        args = [e for e in load_light(root).generate_launch_description().entities if isinstance(e, DeclareLaunchArgument)]
        return args + [OpaqueFunction(function=setup)]
    return LaunchDescription(declared + [OpaqueFunction(function=with_bundle)])
