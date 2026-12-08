"""[독립 후보 2026-11-29 Claude-03] 실차 LIMO Edge — **무구동(no-drive)** 구성. 센서·추정기·depth 압축·Edge 하트비트·시계 보고·기록만 띄운다.

왜 따로 두나: M6c4의 Edge 구성은 시험 실행기(tests/vnet/run_vnet.sh, tests/gazebo/edge_gazebo_secwd.launch.py) 안에만 있다(결합도 검토 F4).
실차에서 센서·압축·통신·SLAM·기록을 **주행 권한 없이** 확인하려면, 주행 계층(limo_base·Safety Gate·Watchdog·relay)이 없어도 서는 구성이 필요하다.

무구동을 지키는 방법(소프트웨어 쪽, 물리 격리는 별도 확인 — 이 파일로 대신하지 않는다)
  1. 모터 드라이버(limo_base)를 **띄우지 않는다.** limo_base가 이미 떠 있으면 시작을 거부한다(OpaqueFunction 검사).
  2. Edge Command Gate의 출력은 구독자가 없는 전용 이름(/d6/nodrive/gate_sink)으로만 낸다. /cmd_vel·/cmd_vel_raw·/fleet/nav_cmd_vel에
     쓰는 노드를 이 launch는 만들지 않는다. Gate 승인 출처 목록은 비운다(approval_issuers=[] → 모든 승인 거부, fail-closed).
  3. 이 구성의 Gate는 Central의 센서 세대(StagingGuard)가 쓰는 하트비트를 내기 위한 것이다(M6c4 결합: 센서 세대가 Gate 하트비트에 묶여 있음).
없는 것: wheel odom·IMU(limo_base 출력). odom은 F4 ICP(/odometry/lidar_odom → relay → /odom_nav2, odom→base_footprint TF)만 쓴다.

DDS·보안 환경(ROS_DOMAIN_ID, 정적 피어 XML, SROS2 keystore·enclave)은 이 파일이 정하지 않는다: tools/edge_env.example.sh 참고(키 값 없음).
실행 파일 경로는 인자로 받는다(LIMO에 Edge 패키지가 아직 없다 — 빌드·설치는 별도 승인).
사용(예): ros2 launch d5_edge_nodrive.launch.py run_dir:=/home/ROBOT_USER/field_20261130/edge_<id> gate_executable:=... codec_executable:=...
          clock_reporter:=.../edge_clock_reporter.py clock_key_file:=<0600 파일> [use_depth:=true] [record:=true]
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
# Edge 원자료 기록 대상(LIMO 로컬 디스크). depth 원본 영상은 용량이 커서 기본은 제외(record_depth_raw:=true로 켠다).
RECORD_BASE = ['/scan', '/odometry/lidar_odom', '/odom_nav2', '/tf', '/tf_static', '/diagnostics/f4_latency',
               '/camera/depth/camera_info', '/camera/depth/ldc', '/d6/codec/status', '/auto_mapping/depth_status',
               '/edge/heartbeat', '/edge/status_json', '/edge/clock_health', '/edge/clock_probe_resp', '/rosout']
RECORD_DEPTH_RAW = ['/camera/depth/image_raw']
FORBIDDEN_PROCESSES = ('limo_base_node', 'limo_base', 'stall_detector_node', 'watchdog_distributed', 'fleet_motion_watchdog')


def refuse_drive_stack(context):
    """[학습 주석] 모터 경로가 이미 떠 있으면 무구동 구성을 시작하지 않는다. 이름 검사이므로 증명이 아니라 실수 방지다.
    물리 모터 격리와 '/cmd_vel 구독자 0'은 tools/edge_preflight_nodrive.sh와 현장 확인으로 따로 본다."""
    found = []
    for pid in os.listdir('/proc'):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            argv = Path('/proc/%s/cmdline' % pid).read_bytes().split(b'\0')
        except OSError:
            continue
        names = {os.path.basename(a.decode(errors='replace')) for a in argv if a}
        hit = [n for n in FORBIDDEN_PROCESSES if n in names or (n + '.py') in names]
        if hit:
            found.append('%s:%s' % (pid, hit[0]))
    if found:
        raise RuntimeError('NODRIVE_REFUSED: 주행 계층 프로세스가 이미 실행 중 %s' % found[:4])
    run_dir = Path(LaunchConfiguration('run_dir').perform(context))
    if not run_dir.is_absolute() or str(run_dir).startswith('/tmp') or not run_dir.is_dir() or any(run_dir.iterdir()):
        raise RuntimeError('NODRIVE_REFUSED: run_dir은 /tmp 밖의 비어 있는 기존 절대 경로여야 한다(기록 덮어쓰기 방지): %s' % run_dir)
    for key in ('gate_executable', 'codec_executable', 'clock_reporter', 'clock_key_file'):
        p = Path(LaunchConfiguration(key).perform(context))
        if not p.is_file():
            raise RuntimeError('NODRIVE_REFUSED: %s 파일 없음: %s' % (key, p))
    if Path(LaunchConfiguration('clock_key_file').perform(context)).stat().st_mode & 0o077:
        raise RuntimeError('NODRIVE_REFUSED: clock_key_file 권한은 0600이어야 한다')
    return []


def processes(context):
    get = lambda k: LaunchConfiguration(k).perform(context)
    run_dir = Path(get('run_dir'))
    depth = get('use_depth') == 'true'
    actions = []
    # Edge Command Gate: 하트비트·상태만. 출력은 구독자 없는 이름, 승인 출처 없음, Watchdog 감시 없음(주행 계층이 없으므로).
    actions.append(ExecuteProcess(cmd=[get('gate_executable'), '--ros-args', '--params-file', str(HERE.parent / 'config/edge_gate_nodrive.yaml')],
                                  output='screen'))
    if depth:
        # depth 압축(M6c4 run_vnet.sh와 같은 매개변수). 입력은 실제 드라이버 토픽.
        # [실차 차이] Astra 드라이버가 /camera/depth/camera_info를 직접 낸다. 코덱의 camera_info 출력을 같은 이름으로 내면 발행자가 둘이 되어
        # central_net의 센서 발행자 규칙(--sensor-single-publisher)에 걸린다 → 코덱 출력은 /d6/codec/camera_info로 돌리고,
        # central_net은 드라이버의 /camera/depth/camera_info를 받는다(통합 때 이 선택을 확정해야 함).
        actions.append(ExecuteProcess(cmd=[
            get('codec_executable'), '--ros-args', '-p', 'mode:=compress', '-p', 'codec:=zstd3', '-p', 'max_width:=640', '-p', 'max_height:=400',
            '-p', 'max_raw_bytes:=1048576', '-p', 'max_queue_age_ms:=200', '-p', 'link_reliable:=true', '-p', 'link_depth:=2',
            '-p', 'link_max_hz:=0.00',
            '-r', 'camera/depth/image_raw:=/camera/depth/image_raw', '-r', 'camera/depth/camera_info:=/camera/depth/camera_info',
            '-r', 'depth/ldc:=/camera/depth/ldc', '-r', 'depth/camera_info:=/d6/codec/camera_info', '-r', 'status_json:=/d6/codec/status'],
            output='screen'))
    # 시계 보고기: 실제 chronyc, 선언 프로파일 real_no_drive(합성 시계 옵션 없음).
    actions.append(ExecuteProcess(cmd=['python3', '-s', '-u', get('clock_reporter'), '--robot-id', get('robot_id'),
                                       '--hmac-key-file', get('clock_key_file'), '--chrony-source', 'chronyc',
                                       '--edge-profile', 'real_no_drive'], output='screen'))
    if get('record') == 'true':
        topics = RECORD_BASE + (RECORD_DEPTH_RAW if get('record_depth_raw') == 'true' else [])
        actions.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', str(run_dir / 'edge_bag')] + topics, output='screen'))
    return actions


def generate_launch_description():
    args = {'run_dir': '', 'gate_executable': '', 'codec_executable': '', 'clock_reporter': '', 'clock_key_file': '',
            'robot_id': 'limo-01', 'use_depth': 'true', 'record': 'true', 'record_depth_raw': 'false',
            # 아래 TF 값은 기존 실차 launch(limo_integrated_auto_mapping_real.launch.py)의 기본값과 같다. 실측 전 확정값이 아니다.
            'base_footprint_z': '0.0', 'camera_parent_frame': 'base_link', 'camera_optical_frame': 'camera_link',
            'camera_x': '0.084', 'camera_y': '0.0', 'camera_z': '0.03', 'camera_roll': '0.0', 'camera_pitch': '0.0', 'camera_yaw': '0.0'}
    L = LaunchConfiguration
    depth = IfCondition(L('use_depth'))
    sensors = [
        Node(package='tf2_ros', executable='static_transform_publisher', name='static_tf_base_footprint_to_base_link',
             arguments=['--x', '0', '--y', '0', '--z', L('base_footprint_z'), '--yaw', '0', '--pitch', '0', '--roll', '0',
                        '--frame-id', 'base_footprint', '--child-frame-id', 'base_link']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='static_tf_base_to_camera', condition=depth,
             arguments=['--x', L('camera_x'), '--y', L('camera_y'), '--z', L('camera_z'), '--roll', L('camera_roll'),
                        '--pitch', L('camera_pitch'), '--yaw', L('camera_yaw'),
                        '--frame-id', L('camera_parent_frame'), '--child-frame-id', L('camera_optical_frame')]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ydlidar_ros2_driver'), 'launch', 'ydlidar.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('astra_camera'), 'launch', 'dabai.launch.py')), condition=depth),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('limo_description'), 'launch', 'load_urdf.launch.py'))),
        # F4 ICP odom(/scan만 사용)과 단일 odom→base_footprint 발행자. 기존 실차 launch의 estimator_type=f4 구성과 같은 매개변수.
        Node(package='limo_capstone', executable='lidar_scan_matcher_odom_node', name='lidar_scan_matcher_odom_node',
             parameters=[{'use_sim_time': False}]),
        Node(package='limo_capstone', executable='odom_tf_relay_node', name='odom_tf_relay_node',
             parameters=[{'active_odom_topic': '/odometry/lidar_odom', 'nav2_odom_topic': '/odom_nav2', 'odom_frame': 'odom',
                          'base_frame': 'base_footprint', 'use_sim_time': False}]),
        Node(package='limo_depth_obstacles', executable='depth_obstacle_filter_node', name='depth_obstacle_filter', condition=depth,
             parameters=[{'use_sim_time': False, 'height_frame': 'base_footprint', 'input_topic': '/camera/depth/points',
                          'point_stride': 4, 'processing_hz': 4.0, 'data_timeout_sec': 0.75}]),
    ]
    # 수명: 이 구성에는 그래프 전체 종료 가드가 없다(결합도 검토 F1). 한 노드가 죽어도 나머지 센서·기록은 계속된다.
    # 주행 권한이 없는 구성이라 '구성요소 하나 종료 = 정지'가 필요 없다. 무엇이 죽었는지는 launch 로그와 기록에 남는다.
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
                             + [OpaqueFunction(function=refuse_drive_stack)] + sensors + [OpaqueFunction(function=processes)])
