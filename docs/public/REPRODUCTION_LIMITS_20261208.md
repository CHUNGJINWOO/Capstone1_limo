# 재현 한계와 필수 의존성 (2026-12-08)

**이 저장소의 모든 파일이 실행 가능한 제품은 아니다.** 아래 구분을 먼저 확인한다.

## 1. 소스의 구분

| 구분 | 위치 | 상태 |
|---|---|---|
| 정식 소스 | `capstone_ws/src/limo_capstone`, `limo_depth_obstacles`, `m-explore-ros2`, `fleet_control/`(아래 §3 제외) | 빌드·실행 대상. 이번 공개에서 전체 빌드를 다시 하지 않았다 |
| 분산 연구 코드 | `capstone_ws/src/limo_dist_*`, `fleet_control/dist_sim/`, `scripts/distributed/` | 시뮬레이션·격리 연구. 일부 진입점은 실행할 수 없다(§3) |
| 연구 참고용 스냅숏 | `experiments/` | **당시 코드·설정의 기록이다. 실행 가능함을 보장하지 않는다.** 설정·지도·묶음·도구가 빠진 폴더가 많다 |

누락된 설정을 임의의 값이나 예시 값으로 채우지 않았다. 직접 채워 실행한 결과는 이 문서의 시험 결과를 재현한 것이 아니다.

## 2. 정식 소스의 외부 의존성

| 필요한 것 | 쓰는 곳 | 비고 |
|---|---|---|
| `limo_base.launch.py`(AgileX `limo_ros2`의 `limo_base`) | `limo_integrated_auto_mapping_real.launch.py`, `limo_light.launch.py` | 미포함 |
| `load_urdf.launch.py`(LIMO 설명 패키지) | 위 두 launch | 미포함 |
| `dabai.launch.py`(Orbbec `astra_camera`) | `limo_integrated_auto_mapping_real.launch.py` | 미포함. 라이선스 확인 전 |
| YDLidar-SDK | `ydlidar_ros2_driver` 빌드 | 저장소 밖 |
| `experiments/office_limo_sim_20261113/office_limo.world` | `fleet_control/tests/gazebo_web`, `gazebo_depth`의 Gazebo 시험 | 미포함([외부 자산](../EXTERNAL_REFERENCES.md)) |

설치 정보: [docs/third_party.repos](../third_party.repos).

## 3. 공개본에서 실행되지 않는 진입점

| 진입점 | 없는 것 | 증상 |
|---|---|---|
| `scripts/distributed/limoctl` | `config/registry.yaml` | 설정을 읽는 명령이 파일 없음 오류로 끝난다 |
| `fleet_control/dist_sim/run_dist_sim.sh`, `tests/run_isolated.sh`, `tests/run_gazebo.sh`, `central/run_gz_central.sh` | `central_command_adapter.py`와 종단 시험(`isolated_e2e.py`, `gazebo_e2e.py`, `central_e2e.py`) — 주행 승인·래치 관련 호출이 있어 보류 | 실행 중 파일 없음 |
| `scripts/distributed/edge_gate/run_isolated_ros_test.sh` | `limo_dist_edge/scripts/isolated_client.py`(래치 해제 호출) | 실행 중 파일 없음 |
| `scripts/distributed/safety_chain/run_edge_chain_contract.sh` | `edge_chain_contract.py`(래치 해제 호출) | 실행 중 파일 없음 |
| `light_navigation.launch.py` 계열(`nav_1202_*`, `uart_nav_c2`, `d29` 통합본 등) | `nav2_light_nav.yaml`, `ekf_light.yaml`, 외부 `limo_base.launch.py` 등 | launch 실패. 12-02~12-03 목표 주행 구성은 재현할 수 없다 |
| `deploy/dec3/dec3_deploy_limo.sh` | 배포 묶음 `nav_1202_2115.tar.gz`, 묶음 안의 드라이버 빌드 도구 | 접속하기 전에 "묶음 없음"(종료 2) |
| `field_deploy_tilt_20261205/depth/deploy_depth.sh` | 원격에 보내는 패치 `patch_depth.py`, LIMO에 있어야 하는 원본 묶음 `nav_1205_tilt` | 접속하기 전에 "파일 없음"(종료 2) |
| `real_auto_mapping_ready_20261113`, `real_depth_slow_20261113`, `real_depth_slow_cm_20261113` | 실차 스택 실행기 `session.py`와 묶음 생성·수정 도구 | 당시 실차 맵핑 절차를 실행할 수 없다. 이 폴더를 가리키는 시험·스크립트는 실패한다 |
| `field_deploy_tilt_20261205`의 기울기 필터 적용 | `patch_limo.py` | 필터 코드는 있으나 현장 묶음에 연결할 수 없다 |
| `d6_edge_nodrive_20261129_N4d2`의 무구동 수집(`tests/capture_full_isolated.sh`) | 실차용 수집 기동기 `central_capture.sh` | 파일 없음 |
| `d6_deploy_*`의 시험(`tests/test_d6_*.py`) | 대상 배포 도구 | 시험 대상 파일 없음 |
| 12-02~12-05 현장 묶음의 속도 명령 경로 | 제자리 회전 필터 `rotation_escape_node.py`(시험을 생략하고 배포한 회전 명령 노드), `nav2_bringup_check.py` | 현장과 같은 속도 경로를 구성할 수 없다 |
| `experiments/`의 Gazebo 실험 다수 | `rmf_demos` 파생 world·모델 | world를 열 수 없다 |

`experiments/` 안에는 같은 폴더에 없는 파일을 이름으로 가리키는 스크립트·launch가 이 밖에도 수백 개 있다(파일 이름 검색 기준이며 하나씩 실행해 확인하지 않았다).

## 4. 공개하지 않은 실행 도구

실차 접속·원격 설정 변경·설치 파일 덮어쓰기·체크섬 갱신·배포 묶음 생성·서비스 재시작·모터 활성화·안전 래치 해제·호스트 설정 변경을 할 수 있는 실험 스크립트는 동작과 검증 근거를 파일별로 확인하기 전까지 올리지 않는다. 그 결과 **12월 현장 시험의 기동·배포·정지·복구 절차는 공개본만으로 따라 할 수 없다.**

실제로 모터를 움직이는 정지·후진 시험 도구(`wheel_stop_check.py`, `backoff_solo.py`)와 로봇에서 실행하도록 적힌 점검·적용 스크립트도 올리지 않는다. 선별은 파일 이름·경로·머리 설명·호출 형식 기준이므로 **남은 코드에 로봇을 움직이는 기능이 없다는 보증이 아니다.** 속도 명령을 내는 ROS 노드(안전 단계, 탐색기, 후보 제어기 등)는 연구 코드로 남아 있다. 실차에 연결해 실행하지 않는다.

예외로 두 배포 스크립트(§3)는 모의 `ssh`·`scp` 시험(`test_deploy_scripts_mock.py`)과 함께 올린다. 이 시험은 입력 검사와 실패 처리만 확인한다. **실제 대상 선정, 원격 패치의 안전성, 부분 배포 실패 후 복구는 검증하지 않았다.**

이미 이전부터 공개돼 있던 파일(예: `fleet_control/scripts/autostart/`)은 이번 선별의 대상이 아니다.
