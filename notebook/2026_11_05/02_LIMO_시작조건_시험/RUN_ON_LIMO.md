# LIMO 시작 조건 시험 — 2026-11-05

기존에 설치한 Python 자동 맵핑에 두 파일만 적용하는 시험입니다. 자동 위치 추정·이어 맵핑·유리 회피·마진 축소의 검증은 포함하지 않습니다. 실물 검증 전입니다. 정상 영역 탐색 시작과 막힌 시작 위치의 대기·오류 종료만 관찰합니다.

## 1. LIMO에서 교체 전 백업

기존 자동 맵핑 launch를 종료한 후 실행합니다. 기존 light가 실행 중이면 다시 실행하지 않습니다.

```bash
cd ~/capstone_ws
trial_backup="$HOME/capstone_ws/trial_backups/start_condition_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$trial_backup"
cp -p src/limo_auto_mapping/limo_auto_mapping/frontier.py "$trial_backup/"
cp -p src/limo_auto_mapping/limo_auto_mapping/explorer.py "$trial_backup/"
echo "$trial_backup"
```

출력된 백업 경로를 보관합니다. 이후 LIMO_COPY 안의 두 파일만 경로표대로 로봇에 복사합니다. 이는 기존에 추가한 시험 패키지 내부 파일의 교체이며, 기존 LIMO 기본 패키지를 수정하는 작업은 아닙니다.

## 2. 빌드

```bash
cd ~/capstone_ws
python3 -m py_compile src/limo_auto_mapping/limo_auto_mapping/frontier.py src/limo_auto_mapping/limo_auto_mapping/explorer.py
colcon build --packages-select limo_auto_mapping
source install/setup.bash
```

오류가 있으면 실행하지 말고 출력 내용을 확인합니다. 기존 interfaces의 Action 정의는 변경하지 않으므로 이번 두 파일 적용만으로 다른 패키지를 다시 빌드할 필요는 없습니다. rosdep 의존성도 이번 변경으로 추가되지 않습니다.

## 3. 정상 위치에서 새 맵핑

유리벽에서 떨어진 곳에서 먼저 시험합니다. 실물에서는 벽과 로봇을 겹쳐 놓는 cost 100 조건을 만들지 않습니다. 주변에 사람이 없는 공간에서 정지 조작을 준비합니다.

터미널 1: light가 꺼져 있을 때만 실행합니다.

```bash
light
```

별도로 실행 중인 기존 auto_map, explore, slam, nav2, navigation_trial, auto_resume는 종료합니다. RViz는 유지해도 됩니다.

터미널 2:

```bash
cd ~/capstone_ws
source install/setup.bash
mkdir -p mapping_trials/start_condition_logs
set -o pipefail
ros2 launch limo_auto_mapping auto_mapping.launch.py use_sim_time:=false 2>&1 | tee "mapping_trials/start_condition_logs/launch_$(date +%Y%m%d_%H%M%S).log"
```

RViz Fixed Frame은 map으로 설정합니다. /map과 /scan 정합, 로봇 위치 및 global/local costmap을 확인합니다. launch만으로 탐색 주행을 시작하지 않으며 다음 Action 목표가 필요합니다.

터미널 3:

```bash
cd ~/capstone_ws
source install/setup.bash
mkdir -p mapping_trials/start_condition_logs
trial_prefix="$HOME/capstone_ws/mapping_trials/start_condition_$(date +%Y%m%d_%H%M%S)"
set -o pipefail
ros2 action send_goal /auto_mapping limo_mapping_interfaces/action/AutoMapping "{output_prefix: '$trial_prefix', allow_margin_retry: false, max_duration_sec: 0.0}" --feedback 2>&1 | tee "mapping_trials/start_condition_logs/action_$(date +%Y%m%d_%H%M%S).log"
```

0은 세션 전체 제한 없음입니다. Goal rejected라면 반복 전송하지 말고 터미널 2 오류와 설치된 server.py의 0 허용 여부를 확인합니다. 기존 LIMO에서 수정한 server.py를 이번 두 파일 복사로 덮어쓰지 않습니다.

정상 위치에서 목표 선택과 이동을 관찰합니다. 이후 별도 시험을 할 경우 먼저 취소하고 launch를 종료한 뒤 로봇 위치를 옮겨 새 맵핑을 시작합니다. SLAM을 켜둔 채 로봇을 들어 이동하지 않습니다.

## 4. 막힌 시작 위치 관찰

실물에 cost 99/100을 만들려고 벽에 붙이거나 충돌시키지 않습니다. 실제 현장에서 중심 cost가 99 이상으로 감지되는 상황이 발생할 때 다음 흐름을 기록합니다.

- explore_node의 인플레이션 감지 및 대기 로그
- 약 10초 이후 대기 시간 초과 로그 (타이머 주기에 따라 약간 늦을 수 있음)
- Action ABORTED 및 오류 메시지
- 대기 중 불필요한 이동 여부

색상이나 장애물과의 거리만으로 중심 cost 99라고 단정하지 않습니다. cost 1~98은 이번 오류 대기 조건과 다릅니다. 이 시험은 자동 탈출 기능이 아닙니다. 장애물 제거 후 자동 재개는 현재 Gazebo에서도 미검증입니다.

## 5. 취소·정지

별도 터미널에서 실행합니다.

```bash
ros2 service call /auto_mapping/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```

취소 완료와 실제 정지를 확인합니다. 필요한 경우 기존 stop 명령도 사용합니다.

```bash
stop
```

stop은 0 속도 한 번 발행이며 Action 취소나 물리 비상 정지를 대신하지 않습니다. 명령이 반응하지 않거나 충돌 우려가 있으면 로봇의 정지 수단을 사용합니다. send_goal 터미널의 Ctrl+C만으로 목표가 취소됐다고 판단하지 않습니다.

## 6. 필요 시 수동 저장

취소·오류 종료는 자동 저장을 건너뛸 수 있습니다. SLAM launch를 종료하기 전에 새 이름으로 저장합니다.

```bash
cd ~/capstone_ws
save_prefix="$HOME/capstone_ws/mapping_trials/start_condition_saved_$(date +%Y%m%d_%H%M%S)"
ros2 run nav2_map_server map_saver_cli -f "$save_prefix"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$save_prefix'}"
```

두 명령의 성공과 YAML/이미지, posegraph/data 파일을 확인합니다. 기존 C103 파일을 덮어쓰지 않습니다.

## 7. 원복

자동 맵핑 launch를 종료한 뒤, 아래 경로를 1번에서 출력된 실제 백업 경로로 바꿉니다.

```bash
cd ~/capstone_ws
trial_backup="여기에_실제_백업_절대경로"
cp -p "$trial_backup/frontier.py" src/limo_auto_mapping/limo_auto_mapping/frontier.py
cp -p "$trial_backup/explorer.py" src/limo_auto_mapping/limo_auto_mapping/explorer.py
colcon build --packages-select limo_auto_mapping
source install/setup.bash
```

원복 후에도 실행 중인 이전 노드에는 적용되지 않으므로 launch를 새로 실행합니다.
