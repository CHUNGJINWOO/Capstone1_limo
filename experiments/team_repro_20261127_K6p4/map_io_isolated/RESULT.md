# Nav2 map_io 저장·재로드 격리 시험

## 범위와 격리

ROS Humble Nav2 `nav2_map_server` 패키지의 `libmap_io` 실제 `saveMapToFile` 및 `loadMapFromYaml`을 C++ 합성 OccupancyGrid에서 직접 호출했다. ROS node, DDS graph, 센서나 로봇 제어는 생성하지 않았다. 실행 샌드박스에서 AF_INET·AF_INET6·AF_PACKET socket 생성이 모두 EPERM으로 거부됨을 확인했다. 네트워크 namespace 생성은 허용되지 않았고 별도의 관리자 권한 승인 검토가 시간 초과되어 namespace는 만들지 않았다. 따라서 물리 로봇과 통신하지 않는 라이브러리 시험이며 실제 `map_saver_cli`/`map_saver_server`·`map_server` 프로세스의 DDS·서비스·Lifecycle 검증은 아니다.

## 입력과 결과

합성 3×2 grid, 0.05 m/cell, 원점 x=-1.25 m, y=2.5 m, yaw=0.3 rad; 입력 unknown/free/occupied 각각 2/2/2. 각 설정으로 PGM/YAML 저장 후 별도 파일 읽기:

| `free_thresh` | 재로드 unknown/free/occupied | 모든 셀 일치 | 크기·해상도·원점·yaw |
|---|---:|---|---|
| 0.196 | 2/2/2 | PASS | PASS |
| 0.25 | 0/4/2 | FAIL — unknown이 free로 변환 | PASS |

`occupied_thresh` 0.65, trinary, negate 0, 실제 Nav2 map_io 사용. 고정 소규모 합성 자료이므로 모든 map mode·그레이스케일·경계·실제 SLAM 데이터에서 같은 결과를 보장하지 않는다. 0.196만 쓰면 무조건 안전하다고 결론 내리지 않는다.

`run_01.log`: ROS 환경 미source로 `librcutils.so`를 찾지 못해 실행 FAIL, 기록 보존. `run_02.log`·`run_02/`·`run_02.sha256`: ROS Humble source 후 저장·재로드 시험 PASS, 위험 변환 자체는 0.25에서 예상대로 재현. 결과 파일에는 로컬 경로가 포함될 수 있으므로 공개 전 별도 점검한다.

## 재현

ROS 2 Humble 및 `nav2_map_server`, `nav_msgs`, `ament_cmake`, C++17 컴파일러·CMake를 준비한다. 다음은 하드웨어·ROS graph 없는 라이브러리 시험이다. 결과 경로는 미리 없는 디렉터리를 사용한다.

```bash
source /opt/ros/humble/setup.bash
cmake -S experiments/team_repro_20261127_K6p4/map_io_isolated -B <new_build_dir>
cmake --build <new_build_dir>
mkdir <new_empty_result_dir>
<new_build_dir>/map_roundtrip <new_empty_result_dir>
```

실제 CLI 기반 save/reload는 물리 LIMO와 통신할 수 없는 독립 namespace 또는 네트워크가 없는 컨테이너에서 합성 `/map` publisher와 도구만 사용하여 차후 별도 검증한다.
