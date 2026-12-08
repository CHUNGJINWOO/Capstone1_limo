"""SIMULATION 전용 Edge 그래프(보안 + 분산 Watchdog 후보). 기존 dist_sim/launch/edge_gazebo.launch.py의 복사본에서 바꾼 점:
  명령 경로: edge_command_gate(output=/fleet/nav_cmd_vel, Watchdog 상태 필수) → [Motion Watchdog: 실행기가 따로 띄움] → /cmd_vel_raw
             → Safety Gate r12(입력 writer는 fleet_motion_watchdog만) → /cmd_vel_locked → drive_timeout_relay → Gazebo
  보안: 링크 역할 프로세스는 secure_exec(비보안 폴백 금지)와 자기 enclave로, Gazebo 시뮬레이션 노드는 전역 환경의 /d5/sim enclave로 참가한다.
        /d5/sim은 모든 topic을 허용하는 **시뮬레이션 전용** enclave다(실차 정책이 아니다).
원본 파일과 월드 launch는 수정하지 않고 읽기만 한다."""
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))
EXP = os.path.realpath(os.path.join(HERE, '..', '..'))
REPO = os.path.dirname(os.path.dirname(EXP))
FC = os.path.join(REPO, 'fleet_control')


def generate_launch_description():
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('IGN_PARTITION'), 'isolated run only'
    assert os.environ.get('ROS_DOMAIN_ID') in [str(d) for d in range(191, 196)], 'approved domains 191-195 only'
    assert os.environ.get('ROS_SECURITY_ENABLE') == 'true' and os.environ.get('ROS_SECURITY_STRATEGY') == 'Enforce', 'secure candidate only'
    _drive_to = float(os.environ.get('GZ_DRIVE_TIMEOUT_S', '0.2') or 0)
    assert 0 < _drive_to <= 0.2, f'GZ_DRIVE_TIMEOUT_S must be in (0, 0.2] for distributed sim (got {_drive_to})'
    clock = {'use_sim_time': True}
    secx = [os.path.join(EXP, 'security', 'secure_exec.sh')]
    gate = os.path.join(REPO, 'experiments/safety_chain_fix_20261113/candidate_gate_r12/nodes/stall_detector_node.py')
    gate_params = {'use_sim_time': 'true', 'enabled': 'true', 'enable_auto_reverse': 'false', 'enable_auto_rotate_recovery': 'false',
                   'require_operator_unlatch': 'true', 'depth_mode': 'disabled', 'estimator_odom_topic': '/odom_nav2',
                   'input_exclusive_publishers': '[fleet_motion_watchdog]', 'input_writer_status_topic': '/fleet/motion_watchdog/status',
                   'input_max_abs_linear_x': '0.2', 'input_max_abs_angular_z': '0.6'}
    gate_cmd = secx + ['python3', gate, '--ros-args', '-r', '__node:=stall_detector_node', '-r', '/cmd_vel:=/cmd_vel_locked']
    for k, v in gate_params.items():
        gate_cmd += ['-p', f'{k}:={v}']
    edge_bin = os.path.join(os.environ['DIST_WS'], 'install/dist/limo_dist_edge/lib/limo_dist_edge/edge_command_gate')
    estimator = os.environ.get('D5_ESTIMATOR', 'f4')
    if estimator == 'f4':
        odom_node = Node(package='limo_capstone', executable='lidar_scan_matcher_odom_node', parameters=[clock])
    elif estimator == 'plicp':
        # 동일 Odometry 토픽에 F4와 PLICP를 동시에 띄우지 않는다. TF는 기존 relay가 발행한다.
        plicp_file = os.environ['D5_PLICP_NODE']
        if not os.path.isfile(plicp_file):
            raise ValueError('PLICP 후보 파일이 없습니다')
        odom_node = ExecuteProcess(cmd=['python3', '-s', '-B', plicp_file, '--ros-args', '-p',
                                        'use_sim_time:=true', '-p', 'enable_deskew:=false'], output='screen')
    else:
        raise ValueError('D5_ESTIMATOR는 f4 또는 plicp여야 합니다')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(FC, 'tests/gazebo_web/gazebo_world.launch.py'))),
        odom_node,
        Node(package='limo_capstone', executable='odom_tf_relay_node', parameters=[clock, {
            'active_odom_topic': '/odometry/lidar_odom', 'nav2_odom_topic': '/odom_nav2', 'odom_frame': 'odom', 'base_frame': 'base_footprint'}]),
        TimerAction(period=float(os.environ.get('GATE_DELAY_S', '12')), actions=[ExecuteProcess(
            cmd=gate_cmd, output='screen', additional_env={'ROS_SECURITY_ENCLAVE_OVERRIDE': '/d5/safety_gate'})]),
        ExecuteProcess(cmd=secx + [edge_bin, '--ros-args', '-p', 'output_topic:=/fleet/nav_cmd_vel',
                                   '-p', "required_input_topics:=['/scan','/odom']",
                                   '-p', "required_input_types:=['sensor_msgs/msg/LaserScan','nav_msgs/msg/Odometry']",
                                   '-p', f"approval_issuers:=[{int(os.environ.get('DS_APPROVAL_ISSUER', '0'))}]",
                                   '-p', 'watchdog_status_topic:=/fleet/motion_watchdog/status'],
                       output='screen', additional_env={'ROS_SECURITY_ENCLAVE_OVERRIDE': '/d5/edge_gate'}),
    ])
