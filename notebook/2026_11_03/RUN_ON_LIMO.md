# 기존 파일을 유지하면서 새 시험 패키지 실행하기

별도 workspace는 만들지 않는다. 기존 ~/capstone_ws/src 안에 새 패키지 5개를 추가하고, 기존 패키지의 setup.py·package.xml·explore.cpp는 그대로 둔다.

## 1. 복사 위치

현재 LIMO_COPY 또는 LIMO_add_only.zip만 사용한다. 폴더 구조는 다음과 같다.

```text
LIMO_COPY/capstone_ws/src/limo_auto_mapping/          → ~/capstone_ws/src/limo_auto_mapping/
LIMO_COPY/capstone_ws/src/limo_mapping_interfaces/    → ~/capstone_ws/src/limo_mapping_interfaces/
LIMO_COPY/capstone_ws/src/limo_onboard_trials/        → ~/capstone_ws/src/limo_onboard_trials/
LIMO_COPY/capstone_ws/src/limo_mapping_explore/       → ~/capstone_ws/src/limo_mapping_explore/
LIMO_COPY/capstone_ws/src/limo_mapping_explore_msgs/  → ~/capstone_ws/src/limo_mapping_explore_msgs/
```

동일한 파일명이라도 다른 패키지 폴더에 있으면 충돌하지 않는다. 예를 들어 기존 limo_capstone/setup.py와 새 limo_onboard_trials/setup.py는 서로 다른 파일이다. 이름을 바꾸거나 기존 setup.py를 교체하지 않는다.

기존 src 전체를 지우거나 폴더째 교체하지 않는다. 기존 폴더에 같은 이름의 시험 패키지가 이미 있다면 중복 사본을 만들지 말고 해당 패키지 파일을 먼저 비교한다. USB 기존 구성에는 새 이름 5개가 없다.

이전 교체본을 이미 반영한 경우에는 백업 또는 USB 원본에서 기존 setup.py/package.xml/explore.cpp 세 개를 복구한 뒤 사용한다. 현재 배치본에는 복구할 원본을 끼워 넣지 않았으며 기존 원본은 USB에 그대로 있다.

## 2. 기존 workspace에서 새 패키지만 빌드

LIMO에서 기존 경로가 ~/capstone_ws인 경우의 예시다. 실제 위치가 다르면 바꾼다.

```bash
cd ~/capstone_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rosdep install --from-paths src/limo_auto_mapping src/limo_mapping_interfaces src/limo_onboard_trials src/limo_mapping_explore src/limo_mapping_explore_msgs --ignore-src -r -y
colcon build --packages-select limo_mapping_interfaces limo_mapping_explore_msgs limo_mapping_explore limo_onboard_trials limo_auto_mapping --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

새로 여는 터미널마다 다음을 실행한다.

```bash
source /opt/ros/humble/setup.bash
source ~/capstone_ws/install/setup.bash
```

기존 드라이버·URDF·LiDAR는 한 번만 실행한다. 이미 켜져 있다면 추가로 실행하지 않는다.

```bash
ros2 launch limo_capstone limo_light.launch.py
```

파일을 함께 보관할 수 있어도 같은 역할의 SLAM·AMCL·Nav2·탐색기를 동시에 실행하지 않는다. 아래 시험 중 하나의 스택을 선택한다.

## 3. RPP·BT 비교

터미널 2에서 USB YAML 기준 DWB 설정을 실행할 수 있다.

```bash
ros2 launch limo_onboard_trials navigation_trial.launch.py profile:=usb
```

정지·종료 후 BT만 변경한 조건:

```bash
ros2 launch limo_onboard_trials navigation_trial.launch.py profile:=bt
```

정지·종료 후 RPP+BT 조건:

```bash
ros2 launch limo_onboard_trials navigation_trial.launch.py profile:=rpp_bt
```

세 조건을 동시에 실행하지 않는다. 기본 지도는 기존 limo_capstone의 MC_3F_10_15이며 RViz 초기 자세와 scan 정합을 확인한 뒤 같은 목표를 지정한다. 다른 지도는 map:=/실제/지도/map.yaml을 명시한다.

usb profile은 USB의 자동 맵핑 YAML을 명시한 비교 기준이다. 기존 저장 지도 주행 launch의 실제 기본 파라미터와 동일하다고 단정하지 않는다.

선택 시험: profile:=rpp_bt backup:=30은 30cm 후진 BT, profile:=rpp_bt collision_time:=0.6은 0.6초 충돌 예측 시간이다. 기본은 15cm 후진이며 예측 시간 단축을 안전 강화로 설명하지 않는다.

## 4. 기존 centroid와 새 middle 비교

터미널 2에서 맵핑 스택을 실행한다.

```bash
ros2 launch limo_onboard_trials navigation_trial.launch.py mode:=mapping profile:=usb
```

scan, map→base_link TF, map/costmap 갱신을 확인한 뒤 터미널 3에서 둘 중 하나를 실행한다. 이 명령부터 탐색 목표를 보내므로 로봇이 움직일 수 있다.

기존 USB centroid 탐색:

```bash
ros2 launch limo_onboard_trials exploration_trial.launch.py target:=centroid
```

별도 이름으로 추가한 middle 탐색:

```bash
ros2 launch limo_onboard_trials exploration_trial.launch.py target:=middle
```

기존 explore_lite는 바꾸지 않았으므로 centroid로 남는다. middle은 limo_mapping_explore를 실행한다. 탐색기 두 개를 동시에 켜지 않는다. 같은 시작점에서 새 SLAM 세션으로 각각 비교한다.

기본 비교 후 RPP+BT와 middle을 함께 시험하려면 터미널 2를 mode:=mapping profile:=rpp_bt로 실행한다. 이 C++ 탐색에는 Python Action의 마진 축소·자동 저장이 연결되어 있지 않다.

## 5. 새 Python 자동 맵핑 Action

위 스택을 종료하고 터미널 2에서 실행한다. 기존 limo_capstone의 SLAM/Nav2 YAML을 읽기만 하며 수정하지 않는다.

```bash
ros2 launch limo_auto_mapping auto_mapping.launch.py
```

터미널 3에서 첫 시험은 축소 없이 새 출력 경로로 요청한다.

```bash
mkdir -p ~/mapping_trials
ros2 action send_goal /auto_mapping limo_mapping_interfaces/action/AutoMapping \
  "{output_prefix: '$HOME/mapping_trials/python01', allow_margin_retry: false, max_duration_sec: 600.0}" --feedback
```

재시험은 새 prefix를 사용한다. 마진 축소 시험은 다른 prefix에서 allow_margin_retry: true를 명시한다. 실제 LIMO의 마진 변경·복구는 미검증이다. C++ middle과 Python 탐색기는 별도 구현이다.

이어 맵핑은 .posegraph/.data 쌍이 있을 때 이전 launch를 종료하고 실행한다.

```bash
ros2 launch limo_auto_mapping auto_mapping.launch.py \
  posegraph:="$HOME/mapping_trials/python01" start_pose:="[1.2, 0.8, 0.0]"
```

start_pose는 예시이므로 저장 지도 좌표계의 실제 x/y/yaw(rad)로 바꾼다. 복원 지도·scan 정합·TF를 확인한 뒤 새 prefix로 Action을 보낸다. PGM/YAML만으로는 재개할 수 없다.

## 6. 중단과 저장

C++ 탐색 중단:

```bash
ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: false}'
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```

Python Action 취소와 inflation 원복 확인:

```bash
ros2 service call /auto_mapping/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
ros2 param get /global_costmap/global_costmap inflation_layer.inflation_radius
ros2 param get /local_costmap/local_costmap inflation_layer.inflation_radius
```

실제 정지·결과 상태·원래 파라미터를 확인한 뒤 launch를 종료한다. CLI Ctrl+C만으로 목표 취소·정지가 확인되었다고 가정하지 않는다. 강제 종료·전원 차단·통신 단절에는 자동 복구를 보장할 수 없다.

C++ 맵핑 세션은 SLAM이 살아 있을 때 별도로 저장한다.

```bash
mkdir -p ~/mapping_trials
ros2 run nav2_map_server map_saver_cli -f "$HOME/mapping_trials/middle01"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$HOME/mapping_trials/middle01'}"
```

이번 추가 전용 배치본은 노트북의 USB 구성 복사본에 병합해 검사한다. 실제 LIMO 복사·빌드·주행 시험과 성능 계측은 아직 수행하지 않았다.
