# LIMO 실행 안내 — 2026-11-03 보관본

이 안내는 ROS 2 Humble과 기존 LIMO workspace가 설치된 로봇에서 실행하는 예시다. 기존 workspace 경로를 `~/capstone_ws`, 새 시험 workspace를 `~/limo_trial_ws`로 가정했다. 실제 위치가 다르면 해당 경로로 바꾼다. **노트북 경로를 LIMO 실행 경로로 사용하지 않는다.**

## 1. 최초 한 번: 복사·의존성 설치·빌드

이 폴더의 `LIMO_trial_sources.zip`을 LIMO 홈 폴더로 옮겼다는 예시다. 같은 이름의 기존 시험 폴더가 있으면 새 이름을 사용해 이전 파일을 보존한다.

```bash
mkdir -p ~/limo_trial_ws
unzip ~/LIMO_trial_sources.zip -d ~/limo_trial_ws
cd ~/limo_trial_ws
source /opt/ros/humble/setup.bash
source ~/capstone_ws/install/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

압축 파일 안에는 새 패키지 5개가 들어 있다. 기존 LIMO 드라이버·지도·패키지는 교체하지 않는다. ARM 로봇에서는 노트북의 install 폴더를 복사하지 말고 LIMO에서 빌드한다. 이 단계의 실물 빌드는 아직 수행하지 않았다.

## 2. 매 터미널 공통 준비

아래를 **새로 여는 모든 시험 터미널에서** 실행한다. 순서는 ROS → 기존 LIMO workspace → 새 시험 workspace다.

```bash
source /opt/ros/humble/setup.bash
source ~/capstone_ws/install/setup.bash
source ~/limo_trial_ws/install/setup.bash
```

터미널 1에서 기존 드라이버·URDF·LiDAR만 실행한다. 이미 이 구성이 실행 중이면 중복 실행하지 않는다.

```bash
ros2 launch limo_capstone limo_light.launch.py
```

다른 터미널에서 scan과 odom TF를 확인한다. 맵핑/주행 스택을 실행한 뒤에는 map TF와 costmap도 확인한다.

```bash
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_link
```

위 명령은 계속 출력하므로 각각 확인 후 Ctrl+C로 종료하고 다음 명령을 사용한다.

## 3. 실행할 시험 하나 선택

| 목적 | 사용할 실행 구성 | 목표를 보내는 방법 |
|---|---|---|
| 저장 지도로 기존 설정·BT·RPP 비교 | 아래 A | RViz에서 초기 자세·목표 지정 |
| 기존 centroid와 middle 자동 탐색 비교 | 아래 B | 탐색 launch가 자동 목표 전송 |
| 새 Python 자동 맵핑·마진 재시도 | 아래 C | `/auto_mapping` Action 요청 |
| 저장 pose graph로 이어 맵핑 | 아래 D | 재개 launch 후 새 Action 요청 |

A/B/C/D 중 하나의 스택만 사용한다. 기존 자동 맵핑·SLAM·AMCL·Nav2·탐색기가 별도로 실행 중이면 종료하고 시험한다. 드라이버·LiDAR는 한 번만 실행한 상태로 유지한다. 모든 launch를 차례로 동시에 켜는 방식이 아니다.

## A. 저장 지도에서 BT / RPP 비교

터미널 2에서 먼저 USB 기준 설정을 실행한다. 기존 `MC_3F_10_15` 지도는 기존 `limo_capstone` 설치에서 읽는다.

```bash
ros2 launch limo_onboard_trials navigation_trial.launch.py profile:=usb
```

터미널 3에서 Nav2 기본 RViz 화면을 열 수 있다. 이미 RViz가 열려 있다면 기존 화면을 사용해도 된다.

```bash
ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/rviz/nav2_default_view.rviz"
```

RViz에서 `2D Pose Estimate`로 실제 시작 자세를 맞추고 scan 정합을 확인한 뒤, Nav2의 목표 지정 도구로 목표를 보낸다. 지도와 TF가 맞지 않으면 목표를 보내기 전에 해당 연결을 먼저 확인한다.

기준 시험을 끝내고 로봇을 정지한 뒤 터미널 2의 launch를 종료한다. 다음 실행에서 BT만 바꾼다.

```bash
ros2 launch limo_onboard_trials navigation_trial.launch.py profile:=bt
```

같은 방식으로 종료·재시작해 RPP+BT를 시험한다.

```bash
ros2 launch limo_onboard_trials navigation_trial.launch.py profile:=rpp_bt
```

세 조건은 같은 시작점·목표·지도·장애물 조건에서 비교한다. 다른 지도는 launch 뒤에 `map:=/실제/지도/map.yaml`을 지정한다. 기본 `usb`는 USB의 자동 맵핑용 YAML을 명시한 기준이며, 과거 저장 지도 주행 launch의 실제 기본 파라미터와 동일하다고 단정하지 않는다.

기본 BT 후진은 15cm다. 이전 30cm 변형을 따로 비교하려면 `profile:=rpp_bt backup:=30`을 사용한다. RPP 충돌 예측 시간을 별도로 비교하려면 `profile:=rpp_bt collision_time:=0.6`을 명시한다. 이들은 기본 조건과 구분해 기록하며 예측 시간 단축을 안전 강화로 설명하지 않는다.

## B. 기존 centroid / middle 자동 탐색 비교

터미널 2에서 맵핑 스택만 실행한다. 이 단계에는 AMCL·정적 map_server를 쓰지 않는다.

```bash
ros2 launch limo_onboard_trials navigation_trial.launch.py mode:=mapping profile:=usb
```

터미널 3에서 map TF와 costmap 갱신을 확인한다.

```bash
ros2 run tf2_ros tf2_echo map base_link
ros2 topic echo /global_costmap/costmap --once
```

TF 명령은 확인 후 Ctrl+C로 종료한다. 이후 터미널 3에서 **둘 중 하나만** 실행한다. 이 탐색 명령부터는 자동으로 목표를 보내므로 로봇이 움직일 수 있다.

USB의 기존 centroid 탐색:

```bash
ros2 launch limo_onboard_trials exploration_trial.launch.py target:=centroid
```

기존 노트북 middle 수정본 탐색:

```bash
ros2 launch limo_onboard_trials exploration_trial.launch.py target:=middle
```

두 조건을 비교할 때는 탐색기와 맵핑 launch를 종료하고 새 SLAM 세션을 같은 시작점에서 실행한다. 이미 넓힌 지도 위에서 다음 조건을 이어 켜면 공정한 초기 조건 비교가 아니다.

개별 비교를 마친 뒤 RPP+BT와 middle을 함께 시험하려면 터미널 2를 `mode:=mapping profile:=rpp_bt`, 터미널 3을 `target:=middle`로 실행한다. **이 조합에는 새 Python Action의 마진 축소·자동 저장이 연결되어 있지 않다.**

이 시험의 middle은 기존 C++ 수정본이다. 아래 C의 Python 탐색기는 다른 후보 선택 로직을 쓰므로 같은 변경의 검증으로 간주하지 않는다.

## C. 새 Python 자동 맵핑 Action

A/B 스택을 종료한 후 터미널 2에서 실행한다.

```bash
ros2 launch limo_auto_mapping auto_mapping.launch.py
```

이 launch는 SLAM·Nav2·Action 서버를 실행하고 탐색 요청을 기다린다. 터미널 3에서 scan·TF·map·costmap을 확인한 뒤 첫 시험은 마진 축소를 끄고 요청한다.

```bash
mkdir -p ~/mapping_trials
ros2 action send_goal /auto_mapping limo_mapping_interfaces/action/AutoMapping \
  "{output_prefix: '$HOME/mapping_trials/python01', allow_margin_retry: false, max_duration_sec: 600.0}" --feedback
```

출력 경로는 LIMO의 경로다. 재시험할 때는 `python02`처럼 새 prefix로 바꾼다. 기존 출력 파일이 있으면 덮어쓰기 방지를 위해 요청을 거절한다.

조건부 마진 축소를 켜는 시험은 별도 새 prefix에서 `allow_margin_retry: true`로 요청한다. 구현은 원인 정황·costmap 변화·경로 생성이 확인될 때만 inflation을 기본 0.30→0.24m로 줄여 한 회차 더 탐색하고 복구한다. 실제 차체 크기는 줄이지 않는다. 축소 및 복구의 실물 검증은 아직 남아 있다.

정상 탐색 종료 시 지도 이미지/YAML과 pose graph 쌍을 저장한다. 경계가 남거나 후보가 소진되면 부분 지도를 저장하고 Action은 ABORTED일 수 있다. 취소·시간초과·오류에서는 자동 저장을 보장하지 않는다.

## D. 저장 지도를 이어 맵핑

C에서 저장된 `.posegraph`와 `.data` 쌍이 필요하다. PGM/YAML만으로는 재개할 수 없다. 기존 C launch를 종료하고 터미널 2에서 시작한다.

```bash
ros2 launch limo_auto_mapping auto_mapping.launch.py \
  posegraph:="$HOME/mapping_trials/python01" start_pose:="[1.2, 0.8, 0.0]"
```

`[1.2, 0.8, 0.0]`은 형식 예시다. 저장 지도 좌표계에서 로봇의 실제 `[x, y, yaw(rad)]`로 바꾼다. 이전 지도 복원·scan 정합·TF를 확인한 다음 C와 같은 Action을 **새 출력 prefix**로 보낸다. 파일 존재 확인만으로 SLAM 복원 성공이 보장되지는 않는다.

## 4. 중단·조건 변경·지도 보관

A의 목표 주행 또는 B의 탐색을 중단할 때는 별도 터미널에서 Nav2 목표를 취소한다. B에서는 탐색도 먼저 멈춘다.

```bash
ros2 topic pub --once /explore/resume std_msgs/msg/Bool '{data: false}'
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```

C/D의 Action은 다음으로 취소한다.

```bash
ros2 service call /auto_mapping/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
ros2 param get /global_costmap/global_costmap inflation_layer.inflation_radius
ros2 param get /local_costmap/local_costmap inflation_layer.inflation_radius
```

Action 완료/취소 상태와 실제 로봇 정지, inflation 원복을 확인한 뒤 launch를 종료한다. 기본 원래 값은 양쪽 0.30이며 시험 전 변경했다면 그 값을 기준으로 확인한다. CLI의 Ctrl+C만으로 goal 취소·정지가 확인되었다고 가정하지 않는다. 전원 차단·강제 종료에는 자동 복구를 보장하지 않는다.

B처럼 자동 저장 Action이 없는 맵핑 세션을 보관하려면 SLAM launch가 살아 있을 때 별도로 저장한다. 새 파일명을 사용한다.

```bash
mkdir -p ~/mapping_trials
ros2 run nav2_map_server map_saver_cli -f "$HOME/mapping_trials/middle01"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$HOME/mapping_trials/middle01'}"
```

## 5. 기록할 결과

실물 시험에서는 실행 profile·target·지도·시작 자세·목표·주행 모드·반복 횟수를 남긴다. 성공 여부, 도착 오차, 장애물 최소 간격, 정지·재출발을 실제 관찰/계측과 구분해 기록한다. 계측하지 않은 항목은 미계측으로 둔다.

이 보관본은 노트북 빌드·검사 결과를 함께 보존한 것이며, 이 안내의 실물 명령을 실제 LIMO에서 수행했다는 뜻이 아니다. 먼저 작은 통제 구역에서 기본 조건을 확인하고 조건을 하나씩 바꿔 비교한다.
