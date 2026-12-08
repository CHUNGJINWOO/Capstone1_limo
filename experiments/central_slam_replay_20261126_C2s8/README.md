# Central SLAM rosbag 재생 시험 (2026-11-26, 노트북 단독 — 실차·실제 네트워크 미사용)

## 목적
LIMO가 기록한 센서 입력만으로 노트북(Central)에서 F4 ICP → odom_tf_relay → slam_toolbox를 다시 계산해, 온보드 결과(같은 bag에 기록된 F4 출력·map→odom TF·저장 지도)와 같은지, TF 발행 권한·timestamp·재생 시계가 올바른지 확인한다. 분산 구조에서 "센서는 Edge, 추정·SLAM은 Central"로 옮겨도 같은 결과가 나오는지의 기준선이다(네트워크 영향은 별도 가상망 시험).

## 입력과 원본 보호
- 원본: 메인 체크아웃 `local_data/raw_results/limo_runs/20261119_auto_map_depth/`(LIMO 기록 505.4 s, 154,456 메시지). 원본은 열지 않고 해시 대조한 사본만 재생했다. 원본 6개 파일 SHA-256 시험 전후 동일(`logs/source_bag_before.sha256`, 사후 `sha256sum -c` OK).
- 재생 토픽: `/scan`(F4 입력), `/scan_slam`(244빔 정규화본, SLAM 입력 — 현장 런치 `scan_normalizer:=true`와 같게), `/tf_static`. **재생하지 않음**: `/tf`, `/map`, `/odom_nav2`, `/odom` — 온보드 추정 결과라 함께 재생하면 map→odom·odom→base_footprint를 두 곳이 발행하게 된다. 비교 기준으로 분석 단계에서만 읽는다.
- 코드: F4 `lidar_scan_matcher_odom_node.py` SHA-256 0c8e898a…(이 작업트리 = 11-25 실차 q13 설치본과 동일). 11-19 기록 당시 실차 설치본과의 동일성은 직접 확인하지 못했으나 출력이 5036/5036 일치(아래)해 같은 동작으로 판단. `integrated_slam_params.yaml` 54a7e700…, `scan_topic`만 `/scan_slam`으로 바꾼 사본 사용(`slam_params.diff`). slam_toolbox 2.6.10(apt), use_sim_time=true, `ros2 bag play --clock 100`.
- 격리: `unshare -rn` 루프백 전용 netns, ROS_DOMAIN_ID=221, ROS_LOCALHOST_ONLY=1(프로세스 환경 변수만). 기본 RMW(Fast DDS)·전역 설정 무변경. 대용량 출력(bag, 지도)은 git 제외 경로 `local_data/raw_results/central_slam_replay_20261126_C2s8/<run>/`, 분석 결과는 이 폴더 `results/`.

## 실행
`scripts/run_replay.sh <bag 사본> <출력 폴더> <배속>` → `scripts/analyze_replay.py <bag 사본> <온보드 map 폴더> <출력 폴더>`.

## 결과
(results/SUMMARY.md 참조 — 실행별 원자료 `results/<run>_analysis.json`)
