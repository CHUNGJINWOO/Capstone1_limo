# LIMO에 넣을 파일과 경로

복사할 것은 **`LIMO_COPY/` 안의 파일만**이다. 별도 시험 workspace를 만들지 않는다.
아래 경로는 기존 LIMO workspace가 `~/capstone_ws`인 경우다. USB의 `capstone1/capstone_ws`가 로봇 내부의 `~/capstone_ws`에 대응한다.

```text
노트북: notebook/2026_11_03/LIMO_COPY/capstone_ws/
   → LIMO: ~/capstone_ws/
```

폴더 구조를 따라 **파일을 병합**한다. 기존 capstone_ws/src나 limo_capstone 폴더 전체를 삭제·교체하지 않는다.
원래 파일이 있는 3개만 아래 수정본으로 교체하고, 새 파일은 표시된 위치에 추가한다. 교체 전에 그 3개 원본은 파일명 뒤에 `.before_2026_11_03` 등을 붙여 보관한다.

## 기존 파일 3개 교체

| 노트북 LIMO_COPY 기준 파일 | LIMO 대상 경로 | 변경 이유 |
|---|---|---|
| `capstone_ws/src/limo_capstone/package.xml` | `~/capstone_ws/src/limo_capstone/package.xml` | 시험 launch에 필요한 런타임 의존성 선언 |
| `capstone_ws/src/limo_capstone/setup.py` | `~/capstone_ws/src/limo_capstone/setup.py` | 추가한 BT XML도 설치되도록 glob 한 줄 변경 |
| `capstone_ws/src/m-explore-ros2/explore/src/explore.cpp` | `~/capstone_ws/src/m-explore-ros2/explore/src/explore.cpp` | 기존 탐색 목표·제외 판정을 middle로 통일 |

## 새 파일 22개 추가

| 노트북 LIMO_COPY 기준 파일 | LIMO 대상 경로 |
|---|---|
| `capstone_ws/src/limo_auto_mapping/UPSTREAM_LICENSE` | `~/capstone_ws/src/limo_auto_mapping/UPSTREAM_LICENSE` |
| `capstone_ws/src/limo_auto_mapping/config/explore.yaml` | `~/capstone_ws/src/limo_auto_mapping/config/explore.yaml` |
| `capstone_ws/src/limo_auto_mapping/launch/auto_mapping.launch.py` | `~/capstone_ws/src/limo_auto_mapping/launch/auto_mapping.launch.py` |
| `capstone_ws/src/limo_auto_mapping/limo_auto_mapping/__init__.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/__init__.py` |
| `capstone_ws/src/limo_auto_mapping/limo_auto_mapping/explorer.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/explorer.py` |
| `capstone_ws/src/limo_auto_mapping/limo_auto_mapping/frontier.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/frontier.py` |
| `capstone_ws/src/limo_auto_mapping/limo_auto_mapping/policy.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/policy.py` |
| `capstone_ws/src/limo_auto_mapping/limo_auto_mapping/server.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/server.py` |
| `capstone_ws/src/limo_auto_mapping/package.xml` | `~/capstone_ws/src/limo_auto_mapping/package.xml` |
| `capstone_ws/src/limo_auto_mapping/resource/limo_auto_mapping` | `~/capstone_ws/src/limo_auto_mapping/resource/limo_auto_mapping` |
| `capstone_ws/src/limo_auto_mapping/setup.cfg` | `~/capstone_ws/src/limo_auto_mapping/setup.cfg` |
| `capstone_ws/src/limo_auto_mapping/setup.py` | `~/capstone_ws/src/limo_auto_mapping/setup.py` |
| `capstone_ws/src/limo_capstone/config/nav2_bt_trial_params.yaml` | `~/capstone_ws/src/limo_capstone/config/nav2_bt_trial_params.yaml` |
| `capstone_ws/src/limo_capstone/config/nav2_rpp_trial_params.yaml` | `~/capstone_ws/src/limo_capstone/config/nav2_rpp_trial_params.yaml` |
| `capstone_ws/src/limo_capstone/config/recovery_backup15.xml` | `~/capstone_ws/src/limo_capstone/config/recovery_backup15.xml` |
| `capstone_ws/src/limo_capstone/config/recovery_backup30.xml` | `~/capstone_ws/src/limo_capstone/config/recovery_backup30.xml` |
| `capstone_ws/src/limo_capstone/launch/limo_middle_trial.launch.py` | `~/capstone_ws/src/limo_capstone/launch/limo_middle_trial.launch.py` |
| `capstone_ws/src/limo_capstone/launch/limo_nav2_trial.launch.py` | `~/capstone_ws/src/limo_capstone/launch/limo_nav2_trial.launch.py` |
| `capstone_ws/src/limo_capstone/limo_capstone/trial_config.py` | `~/capstone_ws/src/limo_capstone/limo_capstone/trial_config.py` |
| `capstone_ws/src/limo_mapping_interfaces/CMakeLists.txt` | `~/capstone_ws/src/limo_mapping_interfaces/CMakeLists.txt` |
| `capstone_ws/src/limo_mapping_interfaces/action/AutoMapping.action` | `~/capstone_ws/src/limo_mapping_interfaces/action/AutoMapping.action` |
| `capstone_ws/src/limo_mapping_interfaces/package.xml` | `~/capstone_ws/src/limo_mapping_interfaces/package.xml` |

## 옮기지 않는 것

- 이전 5개 패키지 전체 묶음, records, README, 검사 파일, build/install/log, 기존 지도·드라이버·URDF·센서 소스는 옮기지 않는다.
- 이전 별도 패키지인 limo_onboard_trials, limo_mapping_explore, limo_mapping_explore_msgs는 이번 배치본에서 사용하지 않는다.
- 기존 limo_capstone의 nav2_explore_params.yaml, slam_params.yaml, explore.yaml은 그대로 재사용하므로 배치본에 넣지 않았다.
- 새 Python 자동 맵핑은 별도 기능이므로 limo_auto_mapping과 limo_mapping_interfaces의 필수 파일만 새로 추가한다.

## 파일 반영 후 LIMO에서 빌드

기존 로봇 workspace에서 변경된 패키지만 다시 빌드한다. 로봇에서 사용 중인 기존 install 환경을 먼저 불러온다.

```bash
cd ~/capstone_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
rosdep install --from-paths src/limo_capstone src/m-explore-ros2/explore src/limo_auto_mapping src/limo_mapping_interfaces --ignore-src -r -y
colcon build --packages-select limo_mapping_interfaces explore_lite limo_capstone limo_auto_mapping --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

ROS 2 Action을 만들기 위한 CMakeLists.txt/package.xml/resource 파일은 실행 코드는 아니지만 빌드·설치에 필요하므로 제외하지 않았다.
실행 명령은 RUN_ON_LIMO.md (공개본 미포함)를 따른다. 이전 별도 workspace 안내 대신 이 배치본 기준 명령을 사용한다.

실제 LIMO에 대한 복사·교체·빌드는 아직 수행하지 않았다. 노트북에서는 USB 구성 복사본에 변경 파일을 적용해 검증한다.
