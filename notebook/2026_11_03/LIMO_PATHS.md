# 기존 파일 교체 없이 LIMO에 추가할 경로

현재 LIMO_COPY 또는 LIMO_add_only.zip은 새 패키지 5개만 포함한다. 기존 파일 교체는 0개다.
별도 workspace를 만들지 않고 기존 ~/capstone_ws/src 안에 새 폴더를 추가한다.

## setup.py는 이름 대신 패키지 경로로 구분

```text
~/capstone_ws/src/limo_capstone/setup.py        (기존 원본 유지)
~/capstone_ws/src/limo_onboard_trials/setup.py  (새 시험 패키지)
~/capstone_ws/src/limo_auto_mapping/setup.py    (새 Action 패키지)
```

setup.py는 이 프로젝트의 Python 패키지 빌드 설정 파일명이다. setup_trial.py로 이름만 바꾸지 않는다. CMakeLists.txt/package.xml도 각 패키지 폴더 안에서 독립적으로 존재한다.

## 폴더 대응

| LIMO_COPY 안의 폴더 | LIMO에 추가할 폴더 |
|---|---|
| `capstone_ws/src/limo_auto_mapping/` | `~/capstone_ws/src/limo_auto_mapping/` |
| `capstone_ws/src/limo_mapping_interfaces/` | `~/capstone_ws/src/limo_mapping_interfaces/` |
| `capstone_ws/src/limo_onboard_trials/` | `~/capstone_ws/src/limo_onboard_trials/` |
| `capstone_ws/src/limo_mapping_explore/` | `~/capstone_ws/src/limo_mapping_explore/` |
| `capstone_ws/src/limo_mapping_explore_msgs/` | `~/capstone_ws/src/limo_mapping_explore_msgs/` |

기존 src 폴더 전체를 삭제·교체하지 않는다. 같은 시험 패키지를 이미 옮겼다면 이름이 같은 사본을 두 경로에 두지 말고 먼저 비교한다.

## 파일별 경로 — 47개 모두 추가

| LIMO_COPY 기준 파일 | LIMO 대상 경로 |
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
| `capstone_ws/src/limo_mapping_explore/CMakeLists.txt` | `~/capstone_ws/src/limo_mapping_explore/CMakeLists.txt` |
| `capstone_ws/src/limo_mapping_explore/LICENSE` | `~/capstone_ws/src/limo_mapping_explore/LICENSE` |
| `capstone_ws/src/limo_mapping_explore/config/params.yaml` | `~/capstone_ws/src/limo_mapping_explore/config/params.yaml` |
| `capstone_ws/src/limo_mapping_explore/config/params_costmap.yaml` | `~/capstone_ws/src/limo_mapping_explore/config/params_costmap.yaml` |
| `capstone_ws/src/limo_mapping_explore/include/explore/costmap_client.h` | `~/capstone_ws/src/limo_mapping_explore/include/explore/costmap_client.h` |
| `capstone_ws/src/limo_mapping_explore/include/explore/costmap_tools.h` | `~/capstone_ws/src/limo_mapping_explore/include/explore/costmap_tools.h` |
| `capstone_ws/src/limo_mapping_explore/include/explore/explore.h` | `~/capstone_ws/src/limo_mapping_explore/include/explore/explore.h` |
| `capstone_ws/src/limo_mapping_explore/include/explore/frontier_search.h` | `~/capstone_ws/src/limo_mapping_explore/include/explore/frontier_search.h` |
| `capstone_ws/src/limo_mapping_explore/launch/explore.launch.py` | `~/capstone_ws/src/limo_mapping_explore/launch/explore.launch.py` |
| `capstone_ws/src/limo_mapping_explore/package.xml` | `~/capstone_ws/src/limo_mapping_explore/package.xml` |
| `capstone_ws/src/limo_mapping_explore/src/costmap_client.cpp` | `~/capstone_ws/src/limo_mapping_explore/src/costmap_client.cpp` |
| `capstone_ws/src/limo_mapping_explore/src/explore.cpp` | `~/capstone_ws/src/limo_mapping_explore/src/explore.cpp` |
| `capstone_ws/src/limo_mapping_explore/src/frontier_search.cpp` | `~/capstone_ws/src/limo_mapping_explore/src/frontier_search.cpp` |
| `capstone_ws/src/limo_mapping_explore_msgs/CMakeLists.txt` | `~/capstone_ws/src/limo_mapping_explore_msgs/CMakeLists.txt` |
| `capstone_ws/src/limo_mapping_explore_msgs/LICENSE` | `~/capstone_ws/src/limo_mapping_explore_msgs/LICENSE` |
| `capstone_ws/src/limo_mapping_explore_msgs/msg/ExploreStatus.msg` | `~/capstone_ws/src/limo_mapping_explore_msgs/msg/ExploreStatus.msg` |
| `capstone_ws/src/limo_mapping_explore_msgs/package.xml` | `~/capstone_ws/src/limo_mapping_explore_msgs/package.xml` |
| `capstone_ws/src/limo_mapping_interfaces/CMakeLists.txt` | `~/capstone_ws/src/limo_mapping_interfaces/CMakeLists.txt` |
| `capstone_ws/src/limo_mapping_interfaces/action/AutoMapping.action` | `~/capstone_ws/src/limo_mapping_interfaces/action/AutoMapping.action` |
| `capstone_ws/src/limo_mapping_interfaces/package.xml` | `~/capstone_ws/src/limo_mapping_interfaces/package.xml` |
| `capstone_ws/src/limo_onboard_trials/config/explore.yaml` | `~/capstone_ws/src/limo_onboard_trials/config/explore.yaml` |
| `capstone_ws/src/limo_onboard_trials/config/nav2_bt.yaml` | `~/capstone_ws/src/limo_onboard_trials/config/nav2_bt.yaml` |
| `capstone_ws/src/limo_onboard_trials/config/nav2_rpp.yaml` | `~/capstone_ws/src/limo_onboard_trials/config/nav2_rpp.yaml` |
| `capstone_ws/src/limo_onboard_trials/config/nav2_usb.yaml` | `~/capstone_ws/src/limo_onboard_trials/config/nav2_usb.yaml` |
| `capstone_ws/src/limo_onboard_trials/config/recovery_backup15.xml` | `~/capstone_ws/src/limo_onboard_trials/config/recovery_backup15.xml` |
| `capstone_ws/src/limo_onboard_trials/config/recovery_backup30.xml` | `~/capstone_ws/src/limo_onboard_trials/config/recovery_backup30.xml` |
| `capstone_ws/src/limo_onboard_trials/config/slam_params.yaml` | `~/capstone_ws/src/limo_onboard_trials/config/slam_params.yaml` |
| `capstone_ws/src/limo_onboard_trials/launch/exploration_trial.launch.py` | `~/capstone_ws/src/limo_onboard_trials/launch/exploration_trial.launch.py` |
| `capstone_ws/src/limo_onboard_trials/launch/navigation_trial.launch.py` | `~/capstone_ws/src/limo_onboard_trials/launch/navigation_trial.launch.py` |
| `capstone_ws/src/limo_onboard_trials/limo_onboard_trials/__init__.py` | `~/capstone_ws/src/limo_onboard_trials/limo_onboard_trials/__init__.py` |
| `capstone_ws/src/limo_onboard_trials/limo_onboard_trials/trial_config.py` | `~/capstone_ws/src/limo_onboard_trials/limo_onboard_trials/trial_config.py` |
| `capstone_ws/src/limo_onboard_trials/package.xml` | `~/capstone_ws/src/limo_onboard_trials/package.xml` |
| `capstone_ws/src/limo_onboard_trials/resource/limo_onboard_trials` | `~/capstone_ws/src/limo_onboard_trials/resource/limo_onboard_trials` |
| `capstone_ws/src/limo_onboard_trials/setup.cfg` | `~/capstone_ws/src/limo_onboard_trials/setup.cfg` |
| `capstone_ws/src/limo_onboard_trials/setup.py` | `~/capstone_ws/src/limo_onboard_trials/setup.py` |

## 이번에 변경하지 않는 기존 파일

- 기존 limo_capstone/setup.py와 package.xml은 유지한다.
- 기존 m-explore-ros2/explore/src/explore.cpp도 유지한다. 기존 노드는 centroid를, 새 limo_mapping_explore 노드는 middle을 사용한다.
- 기존 드라이버·센서·URDF·지도·일반 launch도 유지한다.
- 새 패키지의 빌드에 필요한 소스·헤더·설정·설치 메타데이터는 함께 추가한다. 테스트·빌드 결과·기록은 전달하지 않는다.

이전 3개 파일 교체본을 이미 반영했다면 백업/USB 원본으로 해당 3개를 복구한 뒤 추가 전용 방식으로 시험한다.

빌드·실행은 [RUN_ON_LIMO.md](RUN_ON_LIMO.md), 일반 텍스트 대응표는 LIMO_파일_복사경로.txt (공개본 미포함)를 참고한다.

파일은 공존할 수 있지만 같은 역할의 Nav2·SLAM·탐색기를 동시에 실행하지 않는다. 실제 LIMO 시험은 미검증이다.
