# D5 실행 명령 초안 (미실행 — 실차·LIMO 접속 없음)
Edge(LIMO, 모터 잠금) 쪽 — 기존 구성 요소를 *그대로* 쓰고 압축 노드와 Edge Gate 만 추가한다(새 Gateway 없음):
  기존: Base r3(잠금), Astra, LiDAR·Scan Normalizer, F4 ICP, Depth 필터, Safety Gate, Motion Watchdog, Velocity Arbiter  → 기존 real launch(무수정)의 모터 잠금 인자로 기동
  추가: `ros2 run limo_depth_codec depth_codec --ros-args --params-file config/depth_codec_edge_d2.yaml -r depth/ldc:=/camera/depth/ldc -r depth/camera_info:=/camera/depth/camera_info`
        `ros2 run limo_dist_edge edge_command_gate --ros-args --params-file <Edge 실제 입력 토픽에 맞춘 파일>`  (Watchdog 연결 시 watchdog_status_topic 설정)
  환경: `ROS_DOMAIN_ID=<D5 지정>  FASTRTPS_DEFAULT_PROFILES_FILE=config/fastdds_d2_combined_mtu1200.xml  ROS_DISCOVERY_SERVER=<Discovery Server 주소>:11811  ROS_LOCALHOST_ONLY=0`
Central(노트북) 쪽:
  `fast-discovery-server -i 0 -l <Tailscale IP> -p 11811`  (한 호스트에서만; 같은 포트 두 번 금지)
  `python3 scripts/d2_central_staging_node.py --net-domain <D5> --net-xml config/fastdds_d2_combined_mtu1200.xml --local-domain <D3 도메인> --local-xml <D3 shm_local XML> --clock-offset-ns <chrony 측정>`
  D3 런타임: D3 D5_HANDOFF.md 의 `run_isolated.sh ... central_replay.launch.py mode:=distributed_mapping_locked depth:=true fixed2:=true fixed2_variant:=v3 ...`
순서·중단·복구는 D5_RUN_PLAN_20261130.md.
