# 2026-11-05 실패시험 계측 교정

실행 대상은 `04_저속_진단_목표기록`의 실제 `limo_auto_mapping` 패키지다. 자동 맵핑 코드는 변경하지 않고 별도 시험 workspace에서 빌드해 실행했다. 이번 수정은 시험 계측에 한정된다. LIMO에 추가로 옮길 파일은 없다.

- [계측 수정 내용](CHANGES_계측수정상세.md)
- [시험 결과와 한계](REPORT_재시험.md)
- [기계 판독용 관측 요약](records/observations.json)
- [원본 보존 확인](records/verification.json)
- [계측 단위 검사 결과](records/metrics_tests.xml)

시험 도구는 저장소의 `experiments/failure_measurement_audit_20261105/`에 있다. 각 `runs/<실행ID>/`에는 실행 당시 시험 코드 사본, 원시 계측, 노드 로그, `result.json`을 따로 보존한다. 계측 실패나 기동 실패 실행도 지우지 않았다. 대용량 계측·지도·로그는 로컬에서 보존한다.

## 실행 대상과 시험 방법

`ros2 launch limo_auto_mapping auto_mapping.launch.py nav2_profile:=slow use_sim_time:=true`로 SLAM·Nav2·맵핑 서버를 띄운 뒤 실제 `/auto_mapping` Action을 호출했다. `allow_margin_retry=false`, `max_duration_sec=0`이다. 시험 시간은 외부 관측 제한이며, 시간이 지나면 Action 취소 수락과 최종 결과를 따로 확인한다. 단순 좌표 이동 코드로 자동 맵핑을 대신하지 않았다. 교정 주행만 Nav2 없이 직접 저속 명령을 사용했다.

Gazebo의 실제 월드 위치는 관측·시험 장애물 배치에만 썼다. 위치를 맵핑 코드나 Nav2의 현재 위치 입력으로 주입하지 않았다. 원본 모델의 형상·조인트·마찰·센서 설정은 그대로 두고 접촉 센서와 위치 관측만 추가했다.

## 재실행

저장소 루트에서 실행한다. 아래 underlay는 이 노트북에서 확인한 구성이다. 다른 컴퓨터에서는 Gazebo bridge와 기존 LIMO 의존 패키지가 설치된 underlay로 바꿔야 한다. 실물 LIMO용 실행 명령이 아니다.

```bash
source /opt/ros/humble/setup.bash
source capstone_ws/install/setup.bash

cd experiments/failure_measurement_audit_20261105/ws
colcon build --symlink-install \
  --packages-select limo_mapping_interfaces limo_auto_mapping \
  --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
cd ../../..

export ROS_DOMAIN_ID=97
export ROS_LOCALHOST_ONLY=1
export IGN_PARTITION="limo_audit_$(date +%Y%m%d_%H%M%S)"
export GZ_PARTITION="$IGN_PARTITION"
export ROS_LOG_DIR="/tmp/$IGN_PARTITION"
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1

# 먼저 계측 자체를 검증한다. 맵핑 시험이 아닌 별도 벽 접촉 교정이다.
python3 experiments/failure_measurement_audit_20261105/scripts/run_audit.py \
  --scenario calibration --seconds 14

# 새 partition 이름으로 바꾼 뒤 실제 자동 맵핑 시험을 한 번씩 실행한다.
export IGN_PARTITION="limo_audit_D_$(date +%Y%m%d_%H%M%S)"
export GZ_PARTITION="$IGN_PARTITION"
python3 experiments/failure_measurement_audit_20261105/scripts/run_audit.py \
  --scenario D --seconds 65 --dynamic-mode temporary
```

다른 조건은 `A`(미관측 유리 가정), `B1`(책상 접근 시작), `B2`(책상 가까이 시작), `C`(밀집 시작)다. B2 재시도 한도까지 보려면 `--seconds 125`를 사용한다. B1은 이번 교정 후 재시험하지 않았다. D의 `persistent` 모드는 박스를 제거하지 않지만 이번에는 `temporary`만 실행했다. 조건 생성 여부를 결과에서 먼저 확인해야 하며, 시험 시간을 짧게 잡으면 종료 방어까지 관측하지 못할 수 있다.

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONNOUSERSITE=1 \
python3 -m pytest -q -p no:cacheprovider \
  experiments/failure_measurement_audit_20261105/scripts/test_audit_metrics.py
python3 experiments/failure_measurement_audit_20261105/scripts/summarize_results.py
```

동시에 여러 시험을 같은 ROS domain에서 실행하지 않는다. 도구는 자신이 시작한 프로세스 그룹만 종료한다. 기존 로봇·다른 시뮬레이터에 대한 `killall`은 사용하지 않는다.
