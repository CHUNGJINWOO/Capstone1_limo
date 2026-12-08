# 비교 시험 공통 실행 패키지

LIMO_COPY/capstone_ws/src 안의 limo_onboard_trials 전체를 ~/capstone_ws/src/에 넣는다.

- navigation_trial.launch.py: 저장 지도 주행 또는 SLAM+Nav2, usb/bt/rpp_bt 설정 선택.
- exploration_trial.launch.py: 기존 centroid 또는 별도 middle 탐색기 선택.
- trial_config.py: 선택한 설정·지도 경로 검사와 BT 경로 구성.
- config/nav2_usb.yaml: USB 기준 DWB 설정.
- config/nav2_bt.yaml: DWB+시험용 복구 동작.
- config/nav2_rpp.yaml: RPP+시험용 복구 동작.
- config/recovery_backup15.xml, recovery_backup30.xml: 후진 거리별 복구 BT.
- config/slam_params.yaml, explore.yaml: 맵핑·탐색 비교용 설정.
- 나머지 메타데이터: ROS 패키지 설치·인식에 필요하므로 함께 복사.

이 패키지는 middle 비교와 RPP/BT 비교에 공통이다. Python 자동 맵핑에는 필요하지 않다. package.xml이 middle 패키지를 의존성으로 선언하므로 현재 구성 그대로 설치하려면 02도 함께 옮긴다. 설정 파일만 기존 limo_capstone에 덮어쓰지 않는다.

실행 명령은 상위 RUN_ON_LIMO.md를 참고한다.
