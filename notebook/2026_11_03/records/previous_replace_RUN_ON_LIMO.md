# 기존 LIMO workspace에 반영하고 실행하기

이 문서는 **LIMO_COPY/ (공개본 미포함)** 추가·수정 파일을 기존 `~/capstone_ws`에 반영하는 방식이다. 새 시험 workspace를 만들지 않는다. ROS 2 Humble 및 USB와 같은 기존 폴더 구성을 기준으로 했으며 실제 로봇 경로가 다르면 그 경로를 쓴다.

## 1. 파일을 넣을 위치

파일별 대응표 LIMO_PATHS.md (공개본 미포함)를 따른다.

```text
LIMO_COPY/capstone_ws/src/limo_capstone/...       → ~/capstone_ws/src/limo_capstone/...
LIMO_COPY/capstone_ws/src/m-explore-ros2/...      → ~/capstone_ws/src/m-explore-ros2/...
LIMO_COPY/capstone_ws/src/limo_auto_mapping/...   → ~/capstone_ws/src/limo_auto_mapping/...
LIMO_COPY/capstone_ws/src/limo_mapping_interfaces/... → ~/capstone_ws/src/limo_mapping_interfaces/...
```

LIMO_COPY의 capstone_ws는 전체 workspace가 아니라 **변경 파일만 있는 부분 폴더**다. 기존 폴더를 지우거나 폴더째 교체하지 말고 파일 단위로 병합한다. 기존 파일이 있는 explore.cpp, setup.py, package.xml 세 개는 원본을 백업한 후 수정본으로 교체한다. 나머지는 새 파일이다.

기존 limo_capstone의 `nav2_explore_params.yaml`, `slam_params.yaml`, `explore.yaml`, `__init__.py`, resource 파일, 지도, 기존 launch는 유지한다. 원래 explore_lite_msgs도 그대로 사용한다. 이전 별도 패키지인 limo_onboard_trials/limo_mapping_explore/limo_mapping_explore_msgs는 이번 방식에 필요하지 않다.

## 2. 기존 workspace에서 재빌드

LIMO에서 실행한다. 기존 빌드 결과가 있다는 전제이며, 변경한 패키지만 선택한다.

```bash
cd ~/capstone_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rosdep install --from-paths src/limo_capstone src/m-explore-ros2/explore src/limo_auto_mapping src/limo_mapping_interfaces --ignore-src -r -y
colcon build --packages-select limo_mapping_interfaces explore_lite limo_capstone limo_auto_mapping --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

새로 여는 모든 시험 터미널에서는 다음 환경을 불러온다.

```bash
source /opt/ros/humble/setup.bash
source ~/capstone_ws/install/setup.bash
```

기존 드라이버·URDF·LiDAR 구성은 한 번만 실행한다. 이미 실행 중이면 추가로 실행하지 않는다.

```bash
ros2 launch limo_capstone limo_light.launch.py
```

이후 아래 시험 중 하나를 선택한다. 기존 SLAM·AMCL·Nav2·탐색기가 켜져 있으면 종료한 후 선택한 스택만 실행한다.

## 3. RPP·BT 목표 주행 시험

다른 터미널에서 USB YAML 기준 DWB 설정을 먼저 실행할 수 있다.

```bash
ros2 launch limo_capstone limo_nav2_trial.launch.py profile:=usb
```

로봇 정지와 launch 종료 후 BT만 바꿔 비교하려면:

```bash
ros2 launch limo_capstone limo_nav2_trial.launch.py profile:=bt
```

RPP+BT 시험:

```bash
ros2 launch limo_capstone limo_nav2_trial.launch.py profile:=rpp_bt
```

세 명령을 동시에 실행하지 않는다. 기존 지도 MC_3F_10_15를 읽으며 RViz에서 실제 초기 자세와 scan 정합을 확인한 뒤 목표를 지정한다. 다른 지도는 `map:=/실제/지도/map.yaml`을 명시한다. 기존 저장 지도 주행 launch는 params_file을 명시하지 않으므로, usb profile이 과거 실행의 실제 기본 파라미터와 동일하다고 단정하지 않는다.

선택 시험으로 `profile:=rpp_bt backup:=30`은 30cm 후진 BT, `profile:=rpp_bt collision_time:=0.6`은 충돌 예측 시간 0.6초를 사용한다. 기본 BT 후진은 15cm이며 예측 시간 축소를 안전 강화로 해석하지 않는다.

## 4. 기존 middle 변경 시험

터미널 2에서 맵핑 스택만 실행한다.

```bash
ros2 launch limo_capstone limo_nav2_trial.launch.py mode:=mapping profile:=usb
```

scan, map→base_link TF, map와 costmap 갱신을 확인한 뒤 터미널 3에서 실행한다. **아래 명령부터 자동 탐색 목표를 보내므로 로봇이 움직일 수 있다.**

```bash
ros2 launch limo_capstone limo_middle_trial.launch.py
```

이 launch는 원래 `explore_lite`를 실행한다. 이번에 교체한 explore.cpp가 middle을 사용하므로 원래 자동 맵핑 launch에서 explore_lite를 실행해도 middle 변경이 적용된다. 기존 centroid와 비교하려면 백업한 기존 explore.cpp를 복구하고 explore_lite를 다시 빌드한 별도 세션에서 같은 조건으로 비교한다. 현재 배치본에는 centroid/middle 동적 전환 기능을 추가하지 않았다.

기본 비교 후 RPP+BT와 조합하려면 터미널 2를 `mode:=mapping profile:=rpp_bt`로 실행한다. 이 C++ 탐색에는 아래 Python Action의 자동 마진 축소·저장이 연결되어 있지 않다.

## 5. 새 Python 자동 맵핑 Action 시험

위 시험 스택을 종료한 뒤 터미널 2에서 실행한다.

```bash
ros2 launch limo_auto_mapping auto_mapping.launch.py
```

기존 limo_capstone의 SLAM/Nav2 YAML을 읽고 요청을 기다린다. 터미널 3에서 첫 시험은 마진 축소 없이 새 출력 경로로 요청한다.

```bash
mkdir -p ~/mapping_trials
ros2 action send_goal /auto_mapping limo_mapping_interfaces/action/AutoMapping \
  "{output_prefix: '$HOME/mapping_trials/python01', allow_margin_retry: false, max_duration_sec: 600.0}" --feedback
```

재시험할 때는 python02처럼 새 prefix를 사용한다. 마진 축소 시험은 다른 prefix에서 `allow_margin_retry: true`를 명시한다. 조건부로 inflation을 0.30→0.24m로 줄여 재시도하고 복원을 시도하지만 실제 LIMO에서는 미검증이다. 기존 C++ middle 코드와 Python 탐색기의 목표 선택은 서로 다르다.

이어 맵핑은 저장된 .posegraph/.data 쌍이 있을 때 이전 launch를 종료한 후 실행한다.

```bash
ros2 launch limo_auto_mapping auto_mapping.launch.py \
  posegraph:="$HOME/mapping_trials/python01" start_pose:="[1.2, 0.8, 0.0]"
```

start_pose는 형식 예시이므로 저장 지도 좌표계의 실제 x/y/yaw(rad)로 바꾼다. 지도 복원·scan 정합·TF를 확인한 뒤 새 prefix로 Action을 보낸다. PGM/YAML만으로는 이어 맵핑할 수 없다.

## 6. 중단·저장

C++ 탐색 중단은 탐색을 멈추고 Nav2 goal도 취소한다.

```bash
ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: false}'
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```

Python Action 취소 및 마진 복원 확인:

```bash
ros2 service call /auto_mapping/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
ros2 param get /global_costmap/global_costmap inflation_layer.inflation_radius
ros2 param get /local_costmap/local_costmap inflation_layer.inflation_radius
```

실제 정지·결과 상태·원래 파라미터 복원을 확인한 뒤 launch를 종료한다. CLI Ctrl+C만으로 목표가 취소되었다고 가정하지 않는다. 전원 차단·SIGKILL·통신 단절에는 자동 복원을 보장할 수 없다.

C++ middle 맵핑처럼 자동 저장 Action이 아닌 세션은 SLAM이 켜져 있을 때 별도로 저장한다.

```bash
mkdir -p ~/mapping_trials
ros2 run nav2_map_server map_saver_cli -f "$HOME/mapping_trials/middle01"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$HOME/mapping_trials/middle01'}"
```

실제 LIMO에서 복사·빌드·주행한 결과는 아직 없다. 노트북에서는 USB 구성 복사본에 이 변경 파일을 병합해 빌드·검사한다. 실제 시험의 성공률·도착 오차·장애물 최소 간격은 계측 후 기록하고, 미계측은 미계측으로 표시한다.
