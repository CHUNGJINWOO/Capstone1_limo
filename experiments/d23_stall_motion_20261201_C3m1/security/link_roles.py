"""링크(Edge) 도메인의 역할별 최소 권한 표. security/make_policy.py가 SROS2 정책 XML로 바꾼다(비밀 없음).

원칙: 각 프로세스가 실제로 만드는 endpoint만 허용한다. 특히
  - /edge/cmd_envelope 발행과 open_session·approve_drive·revoke_drive 호출은 central_net만.
  - reset_latch(Edge·Safety Gate)는 LIMO 앞 운영자 역할(operator_local)만. central_net에는 없다(원격 해제 금지).
  - 센서·안전 상태 발행은 그 생산자만. central_net과 관측자는 구독만.
  - /cmd_vel_raw는 Watchdog만, /cmd_vel_locked는 Safety Gate만, /fleet/nav_cmd_vel은 Edge Gate만 발행한다.
  - /edge/supervision은 central_net만 발행(위조된 '정상' 증거 방지), 하트비트·Nav2 상태·취소 서비스는 중계만 제공.
"""
HB = '/fleet/agent_heartbeat'
NAV_STATUS = '/navigate_to_pose/_action/status'
NAV_CANCEL = '/navigate_to_pose/_action/cancel_goal'
SENSORS = ['/scan', '/odom', '/odom_nav2', '/tf', '/tf_static', '/imu']

ROLES = {
    '/d5/edge_gate': {'node': 'edge_command_gate',
                      'sub': ['/edge/cmd_envelope', '/scan', '/odom', '/fleet/motion_watchdog/status'],
                      'pub': ['/fleet/nav_cmd_vel', '/edge/heartbeat', '/edge/status_json'],
                      'serve': ['/edge/open_session', '/edge/approve_drive', '/edge/revoke_drive', '/edge/reset_latch',
                                '/edge/close_session']},   # [V3] 정상 세션 종료(정지 방향)
    '/d5/central_net': {'node': 'd5_central_net',
                        'pub': ['/edge/cmd_envelope', '/edge/supervision', '/central/clock_probe_req'],
                        # 4C: 시계 증거 두 토픽은 구독하지 않는다(발행자 GID를 보는 수신부만 구독). 프로브 요청 발행은 그대로 둔다.
                        'sub': ['/edge/heartbeat', '/edge/status_json', '/stall_detector/status_json', '/camera/depth/ldc',
                                '/camera/depth/camera_info', '/edge/supervision_token', '/edge/cancel_request',
                                '/fleet/motion_watchdog/status'] + SENSORS,                 # SP1: 게이트 승인 증거(구독만)
                        # SP1: Edge Gate가 하위 Watchdog을 감시하도록 시작됐는지 확인하는 읽기 전용 조회. set_parameters는 주지 않는다.
                        'call': ['/edge/open_session', '/edge/approve_drive', '/edge/revoke_drive', '/edge/close_session',
                                 '/edge_command_gate/get_parameters']},
    # Central 시계 증거 수신부(4C, C++): 시계 토픽 두 개의 **구독만**. 발행·서비스 호출이 없어 명령 경로에 닿지 않는다.
    # central_net과 다른 신원이라, 수신부 인증서로는 명령을 낼 수 없고 central_net 인증서로는 시계 증거를 직접 받을 수 없다.
    # 'common': False — 공통 권한(rosout 발행, 파라미터 서비스·이벤트 발행)을 주지 않는다. 수신부는 그것들을 끄고 만든다.
    # /parameter_events 구독만은 남긴다(rclcpp의 시간 원천이 만든다고 보고 넣었으며 Enforce 시작 시험으로 확인해야 한다).
    '/d5/central_clock_ingest': {'node': 'clock_ingest', 'common': False,
                                 'sub': ['/edge/clock_health', '/edge/clock_probe_resp', '/parameter_events']},
    # LIMO 시계 보고기(P0-3): 자기 상태·프로브 응답 발행과 프로브 요청 구독만. 명령·센서 권한 없음.
    '/d5/edge_clock': {'node': 'd5_edge_clock',
                       'pub': ['/edge/clock_health', '/edge/clock_probe_resp'], 'sub': ['/central/clock_probe_req']},
    '/d5/relay': {'node': 'd5_edge_supervision',
                  'pub': ['/edge/supervision_token', HB, NAV_STATUS, '/edge/cancel_request', '/edge/supervision_status', '/fleet/speed_limit'],
                  'sub': ['/edge/supervision'], 'serve': [NAV_CANCEL]},
    '/d5/watchdog': {'node': 'fleet_motion_watchdog',
                     'pub': ['/cmd_vel_raw', '/fleet/motion_watchdog/status'],
                     # manual_cmd_vel: mode_gate를 켜면 Watchdog가 구독한다. 빠지면 시작 중 SIGSEGV(w03). 발행 권한은 어느 역할에도 없다.
                     'sub': ['/fleet/nav_cmd_vel', HB, '/stall_detector/status_json', NAV_STATUS, '/fleet/speed_limit', '/fleet/manual_cmd_vel'],
                     'call': [NAV_CANCEL]},
    '/d5/safety_gate': {'node': 'stall_detector_node',
                        'pub': ['/cmd_vel_locked', '/stall_detector/status_json', '/stall_detector/virtual_bumper_cloud'],
                        'sub': ['/cmd_vel_raw', '/odom', '/odometry/lidar_odom', '/scan', '/diagnostics/f4_latency', '/odom_nav2',
                                '/imu',                 # [후보 v6s2] 회전 걸림 판정·상태 표시(구독만). 실차 적용은 새 키와 사용자 승인 필요
                                '/auto_mapping/depth_status', '/depth_obstacles/points', '/fleet/motion_watchdog/status', NAV_STATUS],
                        'serve': ['/stall_detector/reset_latch']},
    '/d5/mock_sensors': {'node': 'd5_mock_edge',
                         'pub': ['/scan', '/odom', '/odom_nav2', '/tf', '/tf_static', '/odometry/lidar_odom', '/diagnostics/f4_latency', '/imu',
                                 '/mock_cam/depth/image_raw', '/mock_cam/depth/camera_info', '/camera/depth/points'],
                         'sub': ['/fleet/nav_cmd_vel', '/cmd_vel_locked']},
    '/d5/codec': {'node': 'depth_codec',
                  'pub': ['/camera/depth/ldc', '/camera/depth/camera_info', '/mock/codec_status'],
                  'sub': ['/mock_cam/depth/image_raw', '/mock_cam/depth/camera_info']},
    '/d5/observer_wd': {'node': 'd5_wd_observer',
                        'sub': ['/fleet/motion_watchdog/status', '/stall_detector/status_json', '/edge/supervision_status',
                                '/cmd_vel_raw', '/fleet/nav_cmd_vel', '/cmd_vel_locked', HB]},
    # LIMO 앞 운영자(로컬 해제). 이 인증서는 Central에 두지 않는다.
    '/d5/operator_local': {'node': 'd5_operator_local', 'call': ['/edge/reset_latch', '/stall_detector/reset_latch']},
    # 시험용: Edge 쪽 명령 나이 측정기(구독만)
    '/d5/observer_cmd': {'node': 'd5_cmd_age_probe', 'sub': ['/edge/heartbeat', '/edge/cmd_envelope']},
    # 시험용: 같은 CA의 유효한 인증서를 가졌지만 '관찰'만 허용된 참가자(인증됨 ≠ 권한 있음)
    '/d5/monitor_only': {'node': 'd5_monitor', 'sub': ['/edge/heartbeat', '/edge/status_json']},
}
