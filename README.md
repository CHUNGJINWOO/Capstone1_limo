# LIMO를 이용한 실내 자율 순찰 및 안내

2026학년도 2학기 캡스톤디자인. AgileX **LIMO Pro**와 ROS 2 Humble로 실내 맵핑, 저장 지도 기반 목표 주행, 웹 관제와 방문자 안내를 연결한 프로젝트다.

> [!IMPORTANT]
> 아래 수치는 **시험 조건과 검증 수준을 함께** 읽어야 한다. 실차 결과, Gazebo·격리 시험, 오프라인 분석은 서로 대신하지 않는다. **검증된 비상 정지 수단은 없다.** 근거는 [검증 결과 요약](docs/public/VALIDATION_SUMMARY_20261208.md)과 각 실험 폴더에 있다. 일부 실험 보고서는 [이번 공개에서 보류](docs/PUBLIC_OMISSIONS.md)했다.

## 1. 프로젝트 목표

SSH에서 센서·SLAM·탐색 노드를 하나씩 실행하던 로봇을, 웹에서 맵핑을 시작하고 지도를 저장·등록해 다시 주행에 쓰는 시제품으로 만든다. 장애나 위치 불확실성이 생기면 이동을 제한하고 운영자에게 알린다. 방문자는 휴대폰에서 건물·층 지도를 본다.

## 2. 실제 구현한 기능

| 기능 | 주요 위치 |
|---|---|
| 실차·시뮬레이션 통합 자동 맵핑, 안전 게이트, 정체 감지 | `capstone_ws/src/limo_capstone` |
| Depth 장애물 처리 | `capstone_ws/src/limo_depth_obstacles` |
| 프론티어 탐색(m-explore-ros2 수정) | `capstone_ws/src/m-explore-ros2` |
| 관제 서버, Robot Agent, 임무·권한·지도 관리, 방문자 화면 | `fleet_control/` |
| 건물·캠퍼스 평면도와 2D·3D 보기 | `fleet_control/server`, `fleet_control/tools` |
| Open-RMF Fleet Adapter | `fleet_control/rmf_adapter` |

개발 후보(실차 미적용): 분산 Edge·중앙 구조와 Depth 코덱, Rust 통신 시험, ArUco 위치 보정, 후진 보강 등. 후보의 코드와 시험은 `experiments/`에 있다.

> [!WARNING]
> `experiments/`는 **연구 참고용 스냅숏**이며 실행 가능함을 보장하지 않는다. 설정·지도·배포 묶음·실차 실행 도구가 빠져 있고, 정식 소스 밖의 일부 진입점도 동작하지 않는다. [재현 한계와 필수 의존성](docs/public/REPRODUCTION_LIMITS_20261208.md)을 먼저 본다.

**2026-12 실차에서 실행한 코드는 정식 소스와 다르다.** 배포 묶음은 `experiments/d28_light_onboard_20261202_L1a0/deploy/`를 중심으로 `experiments/`에 있다. 공개 사본은 사설 주소·계정명을 가리고 카메라 설정, 모터 드라이버 수정 도구, 실차 기동·배포 스크립트 대부분을 뺐으므로 **이 사본으로는 재배포·재현할 수 없다.**

## 3. 시스템 아키텍처

```text
LiDAR · Depth · IMU · 바퀴 주행계
        │  TF, EKF
        ▼
SLAM Toolbox(맵핑) / AMCL(저장 지도 주행) ── 지도 ──▶ 지도 등록부
        │
        ▼
Nav2 costmap → 경로 계획 → 제어 → 속도 평활 → 안전 단계(아래 표) → LIMO
        ▲
   explore_lite(탐색)
        ▲
Robot Agent  ⇄  관제 서버(REST·웹)  ⇄  운영자 / 방문자 화면 / Open-RMF
```

**안전 단계는 구성마다 다르다.**

| 구분 | 속도 명령 경로 | 실행 위치 | 확인 수준 |
|---|---|---|---|
| **정식 구현** (`capstone_ws`, `fleet_control`) | Nav2 → velocity_smoother·behaviors → `/fleet/nav_cmd_vel` → Motion Watchdog → `/cmd_vel_raw` → Safety Gate(`stall_detector_node`) → `/cmd_vel_locked`(기본) 또는 `/limo_driver/cmd_vel` → limo_base | `limo_integrated_auto_mapping_real.launch.py` | 격리 ROS 2·모의. 실차는 모터 잠금 관측까지(11-24). 이 구성으로 구동한 결과는 없다 |
| **12월 현장 경량 온보드** (실험 묶음, 정식 소스에 병합하지 않음) | Nav2 → velocity_smoother → Collision Monitor → 제자리 회전 필터(미포함) → `light_safety` → `/cmd_vel_locked`(기본) 또는 `/cmd_vel` → `guarded_motion` 패치를 적용한 limo_base(패치 도구는 미포함) | `experiments/d28_light_onboard_20261202_L1a0/deploy/dist/`의 `light_mapping`·`light_navigation` launch | 12-03~12-06 실차 맵핑·목표 주행에 사용. 정지 거리·명령 만료·하위 보드 단독 정지는 계측하지 않았다. 정식 Motion Watchdog·Safety Gate는 이 경로에 없다 |
| **실험 후보** | 분산 Edge 게이트, Gate r12~r16, Cliff·ArUco·후진 등 | `experiments/`, `capstone_ws/src/limo_dist_*` | Gazebo·격리·오프라인. 실차 미적용 |

두 경로의 시험 결과는 서로 대신하지 않는다. 검증된 비상 정지 수단은 어느 쪽에도 없다.

설계와 결정 기록: [설계 결정과 안전 제약](docs/public/DESIGN_DECISIONS_20261208.md), [ARCHITECTURE.md](ARCHITECTURE.md), [DECISIONS.md](DECISIONS.md).

## 4. 실차 시험 결과

| 항목 | 확인한 결과 | 남은 범위 |
|---|---|---|
| 웹 자동 맵핑 | H107 약 117 m²(12-05), MC관 1층 복도 약 26 m(12-06), MC관 2층 일부·3층 복도 | H107 완주·복귀 미완료. 정식 실측 없음 |
| 저장 지도 목표 주행 | 12-03 MC 3층 1/5, 12-04 H107 3/8, 12-05 21/36(서쪽 수집 회차 8/8) | 날짜·코스가 달라 합산 비교 불가. 절대 도착 오차 미측정. 12-05 집계 근거: [검증 결과 요약 §1.2](docs/public/VALIDATION_SUMMARY_20261208.md) |
| 정지 명령 기록(12-06) | 명시적 정지 6/6, 정지 유지 3/3, 도착 후 정지 7/9(분석 시간 범위 수정 후) | 바퀴 주행계 기록만. 외부 영상 없음. 7/9는 원래 검사기의 3/9를 [분석 범위 수정](docs/public/VALIDATION_SUMMARY_20261208.md) 뒤 다시 판정한 값이며, 수정한 검사기는 아직 공개 저장소에 없다 |
| 방문자 QR | 실제 휴대폰에서 접속 확인 | 안내 요청·안내 주행은 현장 미검증 |
| 정체(12-06 MC 1층) | 계획 실패와 후진 금지가 겹친 정체를 기록으로 분석. 저장 지도·팽창층을 쓴 격리 Nav2에서 시작 셀 문제 재현(당시 실차 비용지도는 미확인) | 근본 원인 미확정 |

## 5. Gazebo 및 격리 시험

- 탐색 목표 유지 방식 변경 시 목표 간 왕복 감소(Gazebo).
- MCU 이상 주입 시 탐색 취소와 웹 상태 변경(격리 ROS 2).
- Open-RMF 목적지 할당·FleetState·도착·취소·Lease 배타(격리 ROS 2, 합성 Agent). 실차 다중 로봇 미확인.
- 통신 지연·시계·DDS·Depth 전송 비교(`experiments/`의 `d1_`, `d5_`, `d26_` 계열).

## 6. 3D 지도

- **도면 기반 표시 모델:** 20개 층의 2D·3D 구성. 실측 지도가 아니다.
- **센서 기반 재구성:** H107 12-05 기록을 RTAB-Map으로 **노트북 오프라인** 처리. 점군 2,975,671점, DB 노드 858개, 최적화 자세 752개, 전역 루프 폐합 83쌍. MC관 1층은 약 124만 점.
- 실시간 3D 맵핑이 아니며 치수·정확도는 검증하지 않았다. 점군·메시 원본은 저장소에 없다.

## 7. 센서 데이터 분석

| 토픽 | H107 수동(12-05, 1,217초) | MC 1층 자동(12-06, 2,758초) |
|---|---|---|
| LiDAR | 10.03 Hz | 10.03 Hz |
| IMU | 99.9 Hz | 99.9 Hz |
| 바퀴 주행계 / EKF | 49.95 / 30.0 Hz | 49.95 / 30.0 Hz |
| 압축 RGB·Depth | 4.75 Hz | 4.54 Hz |

RGB와 가장 가까운 Depth의 메시지 시각 차는 중앙값 7.9 ms·8.95 ms다. 센서 노출 시각은 검증하지 않았다. 분석 도구: `experiments/d56_final_analysis_20261206_G4h9/tools`.

## 8. Alpamayo 오프라인 연구

NVIDIA Alpamayo 2 Edge for Robotics를 노트북 GPU(8 GB)에서 LIMO 영상으로 실행하고 LoRA 학습을 시험했다. **실차 제어에는 연결하지 않았다.**

- 원본 모델의 정지 지시 성공 0/36(12-05 재생).
- 학습 후 평균 경로 오차는 0.408 → 0.215~0.226 m로 줄었지만 끝 방향 오차와 정지 응답이 악화되어 **학습한 Adapter는 적용하지 않았다**(시드 43·44·45에서 재현, 원인 미확정).
- 코드는 Apache-2.0, 가중치는 NVIDIA OneWay Noncommercial License. 가중치·Adapter·학습 캐시는 저장소에 없다.

기록: `experiments/d44_*`, `d45_*`, `d47_*`, `d48_*`.

## 9. 현재 한계와 미검증 항목

- 검증된 비상 정지 수단 없음. 감시자 없이 구동하지 않는다.
- 지도와 도착 위치의 절대 정확도 미측정.
- 실차 배포 묶음이 정식 소스에 승격되지 않았다.
- 안내 주행, 장시간 운용, 다중 로봇 미검증.
- 2026-12-08 공개분은 문법 검사와 일부 시험만 거쳤다. 전체 빌드·실행은 다시 검증하지 않았다.
- 분산 Edge 게이트는 시뮬레이션·격리 시험 단계다. 승인 호출자 인증과 Fleet lease 결속이 없고 승인 철회가 승인 세대를 무효화하지 않는다. 실차 분산 구동 프로파일은 차단 상태로 둔다.
- `ydlidar_ros2_driver` 빌드에는 저장소 밖의 YDLidar-SDK가 필요하다.

## 10. 실행 환경과 외부 의존성

Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, Python 3.10.

```bash
cd capstone_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
```

- LIMO 드라이버(`limo_ros2`)와 Orbbec 카메라 드라이버는 라이선스 확인 문제로 포함하지 않는다. 설치 정보: [docs/third_party.repos](docs/third_party.repos), [docs/EXTERNAL_REFERENCES.md](docs/EXTERNAL_REFERENCES.md).
- 관제 서버 실행: [fleet_control/README.md](fleet_control/README.md).
- 실차 구동 명령은 현장 절차와 안전 확인 없이 실행하지 않는다.

## 11. 문서 안내

2026-11-27 이후의 내용: [검증 결과 요약](docs/public/VALIDATION_SUMMARY_20261208.md) · [설계 결정과 안전 제약](docs/public/DESIGN_DECISIONS_20261208.md) · [재현 한계와 필수 의존성](docs/public/REPRODUCTION_LIMITS_20261208.md) · [공개본에 없는 자료](docs/PUBLIC_OMISSIONS.md) · [공개 정책](docs/PUBLICATION_POLICY.md)

그 이전 기준의 누적 문서: [START_HERE.md](START_HERE.md) · [CURRENT_STATUS.md](CURRENT_STATUS.md) · [CODE_INDEX.md](CODE_INDEX.md) · [VALIDATION.md](VALIDATION.md) · [팀 운영 문서](docs/team/QUICK_START.md)

## 12. 참고 기술과 라이선스

ROS 2 Humble, [Nav2](https://github.com/ros-navigation/navigation2), [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox), [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2), [robot_localization](https://github.com/cra-ros-pkg/robot_localization), [RTAB-Map](https://github.com/introlab/rtabmap), [Open-RMF](https://github.com/open-rmf), [Three.js](https://github.com/mrdoob/three.js)(MIT), [Alpamayo 2 Edge for Robotics](https://github.com/NVlabs/alpamayo2-edge-robotics), AgileX LIMO Pro 매뉴얼.

패키지별 조건은 [docs/EXTERNAL_REFERENCES.md](docs/EXTERNAL_REFERENCES.md)를 따른다. 포함된 외부 소스의 저작권·라이선스 고지는 유지한다. **프로젝트 자체 코드의 라이선스는 아직 정하지 않았다.**
