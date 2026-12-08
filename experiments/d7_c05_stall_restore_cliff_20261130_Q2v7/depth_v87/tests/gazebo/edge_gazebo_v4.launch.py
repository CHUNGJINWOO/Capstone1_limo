# [Claude-05 2026-11-30] fleet_control/dist_sim/launch/edge_gazebo.launch.py의 V4 시험용 사본(원본은 그대로).
# 바꾼 것 두 가지뿐: (1) 저장소 경로 계산(이 파일 위치 기준) (2) Edge Gate 바이너리를 D5_EDGE_GATE(= V4 build_close, V3의
# CloseSession 포함)로 받는다. 없으면 시작하지 않는다(옛 dist 바이너리로 조용히 되돌아가지 않음). 매개변수·노드 구성은 같다.
"""SIMULATION 전용 Edge(LIMO 역할) 그래프: Gazebo LIMO + 기존 Safety Gate + 신규 Edge Command Gate. (claude-02, 2026-11-26)

무엇: Edge 도메인(기본 191) 안에서 "Gazebo가 LIMO 역할"을 하도록 기존 자산을 **수정 없이** 조합한다.
  명령 경로: [브리지가 전달한 CmdEnvelope] → edge_command_gate(output_topic=/cmd_vel_raw)
             → 기존 Safety Gate r12(stall_detector_node, /cmd_vel→/cmd_vel_locked remap, 입력 writer는 edge_command_gate만 허용)
             → 기존 drive_timeout_relay(0.2 s) → /sim/drive_cmd → ros_gz_bridge → Gazebo DiffDrive
  ROS /cmd_vel 에는 endpoint가 없다(기존 격리 구성 규칙과 동일). 실차 launch·실차 토픽은 관여하지 않는다.
재사용(무수정): fleet_control/tests/gazebo_web/gazebo_world.launch.py(월드·모델·센서 브리지·GT), limo_capstone의
  lidar_scan_matcher_odom_node·odom_tf_relay_node(Gate가 요구하는 LiDAR odom·추정 odom), candidate_gate_r12 Gate 스크립트,
  claude-01의 edge_command_gate 바이너리(install/dist, 읽기 전용).
의도적으로 뺀 것: 기존 Motion Watchdog. Watchdog은 Agent 하트비트와 NavigateToPose 상태(둘 다 Central 쪽)를 요구하므로,
  링크 너머로 그 근거를 옮기는 계약이 정해지기 전에는 Edge에서 정당하게 실행할 수 없다(가짜 하트비트 금지) → CP-G06 제안.
  이 구성에서 세션·링크 상실 정지는 Edge Gate가, 센서 신선도·입력 writer 검사는 기존 Gate가 맡는다.
Nav2·SLAM은 띄우지 않는다(Central 배치 대상, 아직 미구성).
"""
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))            # experiments/<V4>/tests/gazebo
REPO = os.path.realpath(os.path.join(HERE, '..', '..', '..', '..', '..'))   # [automap 사본] 실험 폴더 안쪽 한 단계 더 깊다
FC = os.path.join(REPO, 'fleet_control')


def generate_launch_description():
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('IGN_PARTITION'), 'isolated run only'
    assert os.environ.get('ROS_DOMAIN_ID') in [str(d) for d in range(191, 196)], 'approved domains 191-195 only'
    # 분산 sim에서는 Gazebo 쪽 시간 제한 중계(drive_timeout_relay, 실차 STM32 명령 타임아웃 역할)를 끌 수 없다.
    # GZ_DRIVE_TIMEOUT_S=0이면 gz_bridge가 /cmd_vel_locked를 직접 구독하고 DiffDrive가 마지막 명령을 유지한다 → 거부.
    # 상한 0.2 s는 claude-01 실행 프로파일 안(safety.sim_drive_timeout_ms, 미확정)과 같은 값이다.
    _drive_to = float(os.environ.get('GZ_DRIVE_TIMEOUT_S', '0.2') or 0)
    assert 0 < _drive_to <= 0.2, f'GZ_DRIVE_TIMEOUT_S must be in (0, 0.2] for distributed sim (got {_drive_to})'
    clock = {'use_sim_time': True}
    gate = os.environ.get('GATE_SCRIPT') or os.environ.get('D5_GATE_SCRIPT') or os.path.join(REPO, 'experiments/safety_chain_fix_20261113/candidate_gate_r12/nodes/stall_detector_node.py')
    gate_params = {'use_sim_time': 'true', 'enabled': 'true', 'enable_auto_reverse': 'false', 'enable_auto_rotate_recovery': 'false',
                   'require_operator_unlatch': 'true', 'depth_mode': 'disabled', 'estimator_odom_topic': '/odom_nav2',
                   'input_exclusive_publishers': '[edge_command_gate]', 'input_max_abs_linear_x': '0.2', 'input_max_abs_angular_z': '0.6'}
    if os.environ.get('D5_GATE_LIDAR_WINDOW'):          # [Claude-05] STALL 판정 창 후보 노출 시험(clean_env는 D5_*만 넘긴다)
        gate_params['lidar_vel_window_sec'] = os.environ['D5_GATE_LIDAR_WINDOW']
    gate_cmd = ['python3', gate, '--ros-args', '-r', '__node:=stall_detector_node', '-r', '/cmd_vel:=/cmd_vel_locked']
    for k, v in gate_params.items():
        gate_cmd += ['-p', f'{k}:={v}']
    edge_bin = os.environ['D5_EDGE_GATE']
    assert os.path.isfile(edge_bin), 'D5_EDGE_GATE가 없습니다: %r' % edge_bin
    # [depth_v11] D5_DEPTH=1(깊이 경로) 또는 D5_GZ_NVIDIA=1(렌더링 GPU)이면 월드 launch 사본을 쓴다. 둘 다 아니면 이전과 같다.
    depth = os.environ.get('D5_DEPTH') == '1'
    own_world = depth or os.environ.get('D5_GZ_NVIDIA') == '1' or os.environ.get('D5_SCAN_220') == '1'
    world_launch = os.path.join(HERE, 'gazebo_world_depth.launch.py') if own_world else os.path.join(FC, 'tests/gazebo_web/gazebo_world.launch.py')
    extra = []
    if depth:
        codec = os.environ['D5_DEPTH_CODEC']
        assert os.path.isfile(codec), 'D5_DEPTH_CODEC가 없습니다: %r' % codec
        extra = [
            ExecuteProcess(cmd=['python3', '-s', '-B', os.path.join(HERE, 'sim_depth_adapter.py'), '--ros-args', '-p', 'use_sim_time:=true'], output='screen'),
            # base_footprint → 광학 프레임. z=0.19 = 차축 높이 0.045 + 모델의 카메라 높이 0.145(12-01 현장 실측 18~20 cm 기준)(바닥이 z≈0이 되게; 시험에서 확인).
            Node(package='tf2_ros', executable='static_transform_publisher', name='sim_camera_tf', parameters=[clock],
                 arguments=['--x', '0.12', '--y', '0', '--z', '0.19', '--roll', '-1.5707963', '--pitch', '0', '--yaw', '-1.5707963',
                            '--frame-id', 'base_footprint', '--child-frame-id', 'camera_depth_optical_frame']),
            # 실차 d5_edge_real.launch.py와 같은 압축 설정
            ExecuteProcess(cmd=[codec, '--ros-args', '-p', 'mode:=compress', '-p', 'codec:=zstd3', '-p', 'max_width:=640', '-p', 'max_height:=400',
                                '-p', 'max_raw_bytes:=1048576', '-p', 'max_queue_age_ms:=200', '-p', 'link_reliable:=true', '-p', 'link_depth:=2',
                                '-p', 'link_max_hz:=0.00', '-p', 'use_sim_time:=true',
                                '-r', 'camera/depth/image_raw:=/camera/depth/image_raw', '-r', 'camera/depth/camera_info:=/camera/depth/camera_info',
                                '-r', 'depth/ldc:=/camera/depth/ldc', '-r', 'depth/camera_info:=/d6/codec/camera_info',
                                '-r', 'status_json:=/d6/codec/status'], output='screen'),
        ]
    return LaunchDescription(extra + [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(world_launch)),
        # [Claude-05] D5_ODOM_TRIM을 주면 추정기의 trim_percentile만 바꾼다(비교 시험 전용). 비우면 배포 기본값(85).
        Node(package='limo_capstone', executable='lidar_scan_matcher_odom_node', parameters=[clock]
             + ([{'trim_percentile': float(os.environ['D5_ODOM_TRIM'])}] if os.environ.get('D5_ODOM_TRIM') else [])),
        Node(package='limo_capstone', executable='odom_tf_relay_node', parameters=[clock, {
            'active_odom_topic': os.environ.get('ODOM_ACTIVE_TOPIC') or '/odometry/lidar_odom', 'nav2_odom_topic': '/odom_nav2',
            'odom_frame': 'odom', 'base_frame': 'base_footprint'}]),
        # Gate는 센서 준비 뒤 시작(기존 localized_sim과 같은 이유: 초기 센서 공백으로 시작 즉시 래치되는 것 방지)
        TimerAction(period=float(os.environ.get('GATE_DELAY_S', '12')), actions=[ExecuteProcess(cmd=gate_cmd, output='screen')]),
        # Edge Gate: 판정은 LIMO(=이 도메인)의 단조 시계. 필수 로컬 입력은 실제 Gazebo 센서 토픽.
        ExecuteProcess(cmd=[edge_bin, '--ros-args', '-p', 'output_topic:=/cmd_vel_raw',
                            '-p', "required_input_topics:=['/scan','/odom']",
                            '-p', "required_input_types:=['sensor_msgs/msg/LaserScan','nav_msgs/msg/Odometry']",
                            # 승인 출처 allowlist(계약 2026-11-26 09시판). Central Adapter가 같은 DS_APPROVAL_ISSUER를 쓴다.
                            '-p', f"approval_issuers:=[{int(os.environ.get('DS_APPROVAL_ISSUER', '0'))}]"]
                       + (['-p', f"watchdog_status_topic:={os.environ['DS_EDGE_WATCHDOG_TOPIC']}"] if os.environ.get('DS_EDGE_WATCHDOG_TOPIC') else []),
                       output='screen'),
    ])
