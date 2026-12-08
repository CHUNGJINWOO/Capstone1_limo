# 저장 지도 기반 자율주행 — 기존 구현 조사 (2026-11-27)

범위: 소스·설정·기존 기록 읽기. **이 조사에서 새로 실행해 확인한 항목은 없다.** 기준 코드: 로봇 배포 계열 재구성본(`overnight_integration_20261127_N9k3/deployed_reconstruct`)과 서버 사본(`.../offline_s0/server`).

## 1. 결론
- 지도 등록 → 로드 → 초기 위치 → 위치 확인 → 목표 검사 → NavigateToPose → 취소까지 **서버·Agent·웹 구현이 이미 있다.** 새로 만들 것이 아니라 검증과 허용 조건 정리가 남았다.
- **실차 모터 자율주행은 지금 코드가 의도적으로 거부한다.** `mode:=real` + `allow_missions:=true` 는 Agent 기동 실패다. 이번에 바꾸지 않는다(안전 구조 유지, 변경은 별도 승인).

## 2. 항목별 재사용 대상

| 요구 | 기존 구현 | 지금까지의 검증 | 실차에 남은 일 |
|---|---|---|---|
| 등록 지도 선택·로드 | 서버 `navigation.py` `LOAD`(Lease·`NAVIGATION` ACTIVE·bundle 무결성) / `navigation_panel.js` / Agent `localization_worker.py`(내려받아 SHA 대조, `map_server`+`amcl` 직접 기동) | 격리 운동학 sim 17/17(11/20), Gazebo LOAD·CONFIRMED·목표 성공 1회(11/21) | 미검증 |
| 건물·층·구역 | `map_registry.py`(facility/building/floor/area/version), `registry_upload.js`, SAVE 때 층 선택 | 오프라인·시뮬 | MC6F 실제 층·구역 등록 확인 |
| 초기 위치 | `INITIAL_POSE`: 지도 free 셀 확인 → Agent 가 `/initialpose` 발행(무응답이면 재전송) | 격리 sim | 미검증 |
| 위치 추정 | AMCL(likelihood_field, `scan_topic: scan`, odom=F4/Fixed2 `odom`, `base_footprint`) — 값은 sim 설정 그대로 | sim | **실차 튜닝 없음** |
| 위치 신뢰도 | `CONFIRMED`: 초기 위치 뒤 AMCL 자세 + 공분산(xy ≤ 0.25, yaw ≤ 0.30) + LiDAR 끝점 60 % 이상이 점유 셀, 연속 5회. 40 % 미만 3 s → `DEGRADED` | sim | 임계값 실차 확인. AMCL 은 정지 중 갱신하지 않음 |
| 웹 지도 클릭 목적지 | `goal-check`(지도 안·free·여유 0.20 m) → `POST /missions` | 실제 브라우저 클릭 E2E(Gazebo, 완료 1회) | 미검증 |
| 임무 허용 조건 | `NAVIGATION` 모드, 지도 **VERIFIED**, 위치 `CONFIRMED`, 유휴 Nav2, Lease, 맵핑 세션 종료 | 격리 sim | 자동 맵핑 저장본은 `UNVERIFIED` → 사람 확인 절차 필요 |
| NavigateToPose·상태·도착 | 임무 → Agent `core.py` → Nav2, 결과 상태 보고. 도착 판정 = Nav2 goal checker(xy 0.12 m, yaw 0.6 rad) | sim·Gazebo | 실차 도착 오차 측정 |
| 경로 표시 | Localization Worker 가 plan 수신, 웹 지도 표시 | sim | 화면 확인 |
| 취소·실제 정지 | `POST /missions/{id}/cancel` → Nav2 취소 → 결과 확인 | Gazebo 0.17 s(11/22, **Arbiter 구성**) | 실차 구성은 Watchdog selector — 따로 측정. STM32 정지 미확인 |
| 장애물·재계획 | Nav2 기본 BT(replanning·recovery), costmap static+obstacle+inflation | sim 일부 | **C2 필요**(배포 설정은 LiDAR 장애물 누락) |
| 전역 경로(A*) | `NavfnPlanner`, `use_astar: true`. 저장 지도에서는 Worker 가 `allow_unknown=false` 로 바꾸고 확인 전에는 `CONFIRMED` 를 내지 않음 | sim | — |
| 등록 목적지 | `guide.py` `/guide/destinations`, 방문객 요청 API·`visitor.html` | 격리 ROS 8/0 | 안내자 웹은 1·2 순위 정상화 뒤(D-11) |

## 3. 모드 분리와 `map→odom` 권한

| 가드 | 내용 |
|---|---|
| 서버 | `IDLE/MANUAL/MAPPING/NAVIGATION` 배타. 맵핑 세션이 끝나지 않으면 임무 거부. `NAVIGATION` 을 벗어나면 로드 기록 삭제 |
| Agent 항법 | `NAVIGATION` 요청이 사라지면 `map_server`·`amcl` 종료. 다른 `/map` 발행자(SLAM 등)가 있으면 기동 거부 |
| Agent 맵핑 | START 는 SLAM·Frontier 노드나 `/map` 발행자가 있으면 거부 |
| Launch | `c103_mapping_profile:=true` 스택은 SLAM·Frontier 를 직접 띄우지 않는다 → 같은 스택을 두 모드에 쓸 수 있다 |

남은 확인: 두 가드는 **`/map` 발행자·노드 이름 기준**이다. 전환 전후 `/tf` 의 `map→odom` 발행자가 항상 1개 이하인지는 시험으로 확인해야 한다(미실행).

## 4. 발견한 위험·차이

1. **RPP 충돌 감지 꺼짐**: 배포 Nav2 설정 `use_collision_detection: false`. 장애물 대응은 costmap 재계획과 Gate 에 의존한다. 켜는 것은 설정 변경이므로 시뮬 비교 뒤 승인 대상.
2. **속도 프로파일 의존**: 기본 `desired_linear_vel` 0.32 m/s 는 Gate 입력 상한 0.20 을 넘는다. `c103_mapping_profile:=true`(0.15 m/s)를 빼면 Gate 가 입력을 거부한다. 항법도 같은 프로파일 스택으로 기동한다.
3. **BT recovery 의 후진·회전**: 기본 BT 는 `Spin`(1.57 rad)·`Wait`·`BackUp`(0.30 m, 0.05 m/s)을 포함한다. Gate 는 `enable_auto_reverse: false` 라 후진 속도를 0 으로 바꾼다(D-01, 소스 확인) → BackUp 은 움직이지 않고 실패한다. 회전(Spin)은 통과하며, 후방·측면 여유는 사람이 확인해야 한다. BT 에서 BackUp 을 빼는 것은 설정 변경 후보다.
4. **지도 VERIFIED 전환 경로 없음**: 임무는 VERIFIED 지도만 허용하는데, 서버는 `verify`·`revoke`·`quarantine` POST 를 일부러 연결하지 않았다(`http_api.py` 주석: 권한·Safety Context 정책 결정 전까지 404). 지금은 웹에서 지도를 확정할 수 없다. 누가 어떤 증거로 확정하는지 **정책 결정**이 필요하다(오프라인 시험은 Python API 사용).
5. **dry-run(모터 잠금 항법)의 실차 조건**: `real_nav_dry_run` 은 Watchdog selector, 잠긴 출력 경로, `ROS_LOCALHOST_ONLY=1`, **ROS 도메인 0·77 이 아닐 것**을 요구한다(`navigation_localization` 조건). 실차 표준 도메인 77 에서는 위치 추정 worker 가 거부된다. 현장 적용 전에 도메인과 출력 경로 조건을 시험해야 한다.
6. Gazebo 에서 남은 항목(11/22): ICP 회전 과소 추정에 따른 AMCL 추적 상실, LiDAR 평면 밖 낮은 장애물 충돌 — 실차에도 해당.

## 5. 단계 (모터 구동은 마지막)

| 단계 | 내용 | 승인 |
|---|---|---|
| N-A | 오프라인 S0(배포 계열): dry-run 으로 LOAD → CONFIRMED → 목표 검사 → dry-run 임무 → 경로 → 취소, `map→odom` 발행자 확인 | 불필요(오프라인) |
| N-B | 오프라인 시뮬 모터 경로: 이동·도착·취소 정지·장애물 재계획 | 불필요 |
| N-C | 실차 모터 잠금: 저장 지도 LOAD·위치 확인·경로 계획 | 배포·센서 기동 승인 |
| N-D | 실차 구동: Agent 의 real 임무 차단 해제 조건 설계, STM32·정지 수단 확인 | 코드 변경·구동 각각 승인 |
