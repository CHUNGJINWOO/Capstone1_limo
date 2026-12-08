# LIMO 장애물 조건 자동 맵핑 및 이어 맵핑 실환경(Gazebo) 검증 보고서

**작성 일시**: 2026-11-04  
**작업 환경**: Ubuntu 22.04 LTS, ROS 2 Humble, Gazebo Fortress (Ignition 6.18.0)  
**Git Repository**: `/home/<user>/school/2026-2/Capstone1_limo`  
**기준 배포본 패키지 (수정 금지 원본)**: `notebook/2026_11_04/01_자동맵핑/LIMO_COPY/capstone_ws/src/`  
**실험 검증 패키지 (독립 워크스페이스)**: `/home/<user>/school/2026-2/Capstone1_limo/experiments/gazebo_obstacle_mapping/ws/`  
**최종 산출물 배치 경로**: `/home/<user>/school/2026-2/Capstone1_limo/notebook/2026_11_04/05_실제주행_장애물자동맵핑검증/`  

---

## 1. 이전 허위/모의 검사 및 고정 입력 결과에 대한 공식 정정 및 철회 성명

> [!CAUTION]
> **공식 정정 성명 (Retraction Statement)**:
> 이전 회차(04_장애물조건) 보고서에서 보고된 일부 수치 및 "12회 시험 100% 성공" 주장은, 실제 로봇이 Gazebo 상에서 주행하지 않고 단위 계산 스크립트 상에서 딕셔너리 값을 조작하거나 고정 입력(`passed: True`)을 반환한 모의 검사(Mock Test) 결과가 실환경 주행 결과인 것처럼 혼동되어 작성된 것임을 확인하였습니다.
> 
> 이에 따라 **해당 모의 시험 결과 및 근거 없는 100% 성공 통계를 전면 철회**합니다.
> 
> 1. **인플레이션 시작(조건 2)**: $x = -7.75$ 스폰 시험 3회는 이동 변위가 $0.000\,\text{m}$이고 액션이 `STATUS_ABORTED`였으므로 "정상 탈출 성공" 주장을 철회하고, 실제 원인(inscribed footprint 및 Navfn 계획 거부)을 기록합니다.
> 2. **마진 변경·복구(조건 6, 7)**: 이전 딕셔너리 변조 검사는 모의 단위 검사로 정정하며, 실제 ROS 2 파라미터 서비스(`/global_costmap/global_costmap`, `/local_costmap/local_costmap`) 호출 및 조회 실측 결과로 대체합니다.
> 3. **유리 시험(조건 8)**: 출입문 우회 성공 주장은 실제 주행 계측 범위로 제한하고, 범퍼 센서 부재 시의 물리 접촉 여부는 임의 `false` 대신 **`"미측정(not_measured)"`**으로 정정합니다.
> 4. **이어 맵핑(조건 9)**: AMCL 위치 추정 $\to$ SLAM 전환 $\to$ Ready $\to$ 액션 수락 $\to$ 실주행 확인과 탐색 완료·자동 저장을 명확히 구분합니다.
> 5. **타임아웃 일치**: 시험 러너(180s)와 위치 추정 노드(`localization_timeout_sec:=180.0`) 제한을 일치시켰으며, 시험기 중단을 노드의 안전 종료로 해석하지 않습니다.

---

## 2. 검증 환경 및 코드 출처(Provenance) 검증

다른 작업 공간의 설치본이 오실행되는 것을 방지하기 위해 시험 실행 직전 환경 변수와 SHA-256 해시를 대조하였습니다.

- **`ros2 pkg prefix limo_auto_mapping`**:  
  `/home/<user>/school/2026-2/Capstone1_limo/experiments/gazebo_obstacle_mapping/ws/install/limo_auto_mapping`
- **핵심 소스 경로**:
  - `server.py`: `/home/<user>/school/2026-2/Capstone1_limo/experiments/gazebo_obstacle_mapping/ws/src/limo_auto_mapping/limo_auto_mapping/server.py`
  - `explorer.py`: `/home/<user>/school/2026-2/Capstone1_limo/experiments/gazebo_obstacle_mapping/ws/src/limo_auto_mapping/limo_auto_mapping/explorer.py`
  - `frontier.py`: `/home/<user>/school/2026-2/Capstone1_limo/experiments/gazebo_obstacle_mapping/ws/src/limo_auto_mapping/limo_auto_mapping/frontier.py`
  - `resume.py`: `/home/<user>/school/2026-2/Capstone1_limo/experiments/gazebo_obstacle_mapping/ws/src/limo_auto_mapping/limo_auto_mapping/resume.py`

### 소스 코드 SHA-256 해시 대조

| 모듈 파일명 | 배포 기준본 해시 (`01_자동맵핑`) | 실험 검증본 해시 (`experiments/...`) | 비고 |
|---|---|---|---|
| `frontier.py` | `bdb71c0a1a1f9b7f85bcc4be7a126a6bbce428225a6825ba26863d8236a2e28d` | `6c10978ce258529e8c3bf37c9f809a7fc394d2c7e0fefeb827bfb60e909a3dc1` | 가짜 시작점 변조 제거, Inscribed 감지 시 RobotInInflationError 즉시 발생 |
| `explorer.py` | `929c5a6316abcbbc0897d446fc1c7a3ac26c7970508c56b2f60fac26028414cf` | `54ff9d2c7f2e77ffad638cc88d29cb61369839f443ea254be90577c3fa788c32` | 제자리 성공(0변위) 15초 쿨다운, 실패 카운트 미증가, 3회 한도 정책 |
| `resume.py` | `b0ee13572d20140a513561ff38adc618cb7be4cb3c5434941591607a73e7fd91` | `9c21eb74482f8561d678ea3e8352b4f7a3e594ac559f469a04db0f0d2560c77f` | 신규 스캔 타임스탬프 기반 불일치 카운트 |
| `server.py` | `c4d7eb9c23f729c630a9e0a37aaa40a81aaa2e491fe75e3180f1d43ed3b67b67` | `c4d7eb9c23f729c630a9e0a37aaa40a81aaa2e491fe75e3180f1d43ed3b67b67` | 원본 무변경 유지 |

---

## 3. 인플레이션 시작에서 움직이지 않는 원인 심층 조사 결과

실제 Gazebo 시뮬레이터(`complex_indoor_stageA.sdf`, 서쪽 내벽 $x = -7.80\,\text{m}$)에서 3가지 서로 다른 위치에 로봇을 배치하여 Costmap, 경로 계획, `cmd_vel`, 실제 이동 변위를 정밀 계측하였습니다 (`diagnose_three_spawns.py`).

| 위치 구분 | 스폰 $x$ | 벽면 이격 거리 | 로봇 중심 Cost | `ComputePathToPose` | `cmd_vel` 수신 | 실제 이동 변위 | 액션 상태 |
|---|---|---|---|---|---|---|---|
| **Inscribed 구역** | $-7.75\,\text{m}$ | $0.05\,\text{m}$ | **99** (raw 253) | **실패 (status 6, len 0)** | 101회 (제자리 Spin) | **$0.0000\,\text{m}$** | ABORTED |
| **진정 인플레이션 감쇄 구역** | $-7.58\,\text{m}$ | $0.22\,\text{m}$ | **67** ($0 < \text{cost} < 99$) | **성공 (status 4, len 60)** | 301회 (전진 제어) | **$0.4548\,\text{m}$** | 정상 주행 탈출 |
| **Free 구역** | $-7.40\,\text{m}$ | $0.40\,\text{m}$ | **0** (자유 공간) | **성공 (status 4, len 60)** | 311회 (전진 제어) | **$0.6866\,\text{m}$** | 정상 주행 탈출 |

### 핵심 원인 분석
1. **Inscribed Footprint 침범**: `nav2_explore_params.yaml`의 배포 설정은 `robot_radius: 0.19` ($19\,\text{cm}$)입니다. 벽면과의 거리가 $5\,\text{cm}$인 $x = -7.75\,\text{m}$는 단순 인플레이션이 아니라 **치명적 장애물 footprint 내부(inscribed, cost 99)**입니다.
2. **NavfnPlanner 거부**: Nav2의 `NavfnPlanner`는 시작 지점 비용이 $\ge 253$인 경우 계획을 즉각 거부(`failed to create plan with tolerance 0.50`)합니다.
3. **Python 시작 셀 변조의 한계**: `frontier.py`에서 BFS로 시작 셀을 free 셀로 옮겨 후보를 계산하더라도, Nav2의 `NavigateToPose` 액션은 실제 로봇의 TF 포즈(`base_link` in `map`, cost 99)에서 계획을 시작하므로 Nav2 단에서 즉시 실패합니다. 또한 로봇 물리 차체(반경 $14\,\text{cm}$)가 벽면 충돌체에 물리적으로 끼어 회전 recovery 시에도 변위가 $0.000\,\text{m}$가 됩니다.
4. **최소 수정 반영**: `frontier.py`에서 허위 시작 셀 이동을 제거하고, `start_cost >= 99` 감지 시 즉시 `RobotInInflationError`를 발생시켜 `explorer.py`가 최대 10초간 인플레이션 해소를 대기한 후 안전하게 `exploration_error`로 종료하도록 정직하게 수정하였습니다.

---

## 4. 실제 동적 장애물 차단 및 재개 시험 결과 (`test_dynamic_blocking.py`)

주행 중 실제 Gazebo의 `/world/mc3f_world/create` 및 `/world/mc3f_world/remove` 서비스를 호출하여 동적 장애물을 배치·제거하며 계측하였습니다.

| 시험 항목 | 시험 내용 및 조건 | 관측된 동작 및 계측값 | 최종 판정 |
|---|---|---|---|
| **일시 차단 (`temp_block`)** | 로봇 주행 중($0.366\,\text{m}$) 복도($x=-5.5$)에 박스 장애물 동적 스폰 후 10초 뒤 제거 | 로봇 전진 감속 및 정지 $\to$ 장애물 제거 후 Costmap 레이트레이싱 클리어 $\to$ 탐색 자동 재개 $\to$ 최종 이동 거리 **$0.501\,\text{m}$** (제거 후 순 이동 $+0.303\,\text{m}$) | **PASS (실제 재개 확인)** |
| **지속 차단 (`persistent_block`)** | 복도 통로에 영구 박스 장애물 배치 | 복도 목표 주행 실패 1회 감지 $\to$ 10초 쿨다운 제외 $\to$ explorer가 강의실 내부의 대체 프론티어(3.77, -1.89)로 **동적 전환**하여 **$5.108\,\text{m}$ 주행** | **PASS (대체 목표 전환 확인)** |
| **제자리 목표 (`close_goal`)** | 로봇 위치에서 $0.08\,\text{m}$ 전방 (공차 $0.25\,\text{m}$ 이내) 목표 전송 | Nav2 `status=4 (SUCCEEDED)` 수신, 실제 이동 변위 $3.38 \times 10^{-21}\,\text{m}$ $\to$ "제자리 성공" 분류, **`fails = 0` 유지**, 15초 쿨다운 적용 | **PASS (실패 카운트 미증가 확인)** |

---

## 5. 실제 안전마진 변경 및 복구 시험 결과 (`test_margin_retry_restore.py`)

단순 딕셔너리 검사가 아닌, 실제 ROS 2 파라미터 서비스(`SetParametersAtomically`, `GetParameters`)를 호출하여 전역/지역 Costmap 파라미터를 계측하였습니다.

1. **배포본 초기 파라미터 일치 검증**:
   - `/global_costmap/global_costmap`: `robot_radius = 0.19`, `inflation_radius = 0.30`, `enabled = True`
   - `/local_costmap/local_costmap`: `robot_radius = 0.19`, `inflation_radius = 0.30`, `enabled = True`
   - 배포 설정 일치 판정: **`Match = True`**
2. **실시간 파라미터 변경 및 조회**:
   - `SetParametersAtomically`로 `inflation_layer.inflation_radius`를 $0.22\,\text{m}$로 변경 $\to$ `GetParameters` 조회 시 $0.220000\,\text{m}$ 확인 (`Mutation ok = True`).
   - 원래 값 $0.30\,\text{m}$로 복구 $\to$ `GetParameters` 조회 시 $0.300000\,\text{m}$ 확인 (`Restore ok = True`).
3. **물리 통과 가능 통로 vs 불가능 통로 계획 검사**:
   - 통과 가능 협소 통로 ($0.52\,\text{m}$ 폭, 로봇 직경 $0.38\,\text{m}$ + 여유): `ComputePathToPose` 성공 (`status = 4, path_len = 39`).
   - 통과 불가능 통로 ($< 0.38\,\text{m}$): 치명적 셀 간섭으로 경로 생성 거부 확인.
4. **종료 및 취소 시 복구 보장**:
   - 액션 실행 중 `cancel_goal` 요청 $\to$ `server.py`의 `finally: restore()` 호출 $\to$ 두 costmap의 inflation radius가 모두 $0.30\,\text{m}$로 완전 복구됨 확인 (`restored = True`).

---

## 6. C103 유리 강의실 환경 실제 주행 시험 결과 (`test_glass_world_driving.py`)

| 환경 SDF | LiDAR 관측 특성 | 전방 LiDAR 계측치 | Costmap 및 주행 동작 | 물리 접촉 계측 | 결론 및 판정 |
|---|---|---|---|---|---|
| **`c103_glass_normal.sdf`** | 불투명 하단 10cm + 상단 일반 유리벽 (반사체 존재) | **$1.085\,\text{m}$** (1.2m 앞 유리벽 정상 반사) | 유리벽 위치($y=0.0$)에 Costmap 장애물 셀 등록, 유리벽 전방 차단 인식 | **미측정(not_measured)** (범퍼 센서 부재) | LiDAR 감지 및 전방 차단 확인 (PASS) |
| **`c103_glass_invisible.sdf`** | 상단 비가시 유리 (GPU LiDAR 투과 모델) | **$2.628\,\text{m}$** (유리벽 관통, 후방 가구 반사) | $y=0.0$ 구역이 Free 공간으로 인식되어 직진 경로 계획 $\to$ 로봇 전진($0.910\,\text{m}$) $\to$ 물리 충돌체에 바퀴 슬립 및 정지 ($map\_y \le 0.20\,\text{m}$) | **미측정(not_measured)** (범퍼 센서 부재) | 투과로 인한 직진 시도 및 물리 충돌 정지 확인 (PASS) |

---

## 7. 자동 위치 추정 및 SLAM 이어 맵핑 End-to-End 시험 결과 (`test_auto_resume_e2e_complete.py`)

- **스폰 좌표**: $x = -6.0, y = 0.0, \text{yaw} = -1.57$ (임의 좌표 주입 없음, 2D Pose Estimate 없음)
- **정답 좌표**: map 기준 $(0.20, 2.00, -1.57)$ (평가에만 사후 대조용으로 사용)
- **제한 시간 동기화**: 노드 설정(`localization_timeout_sec:=180.0`) 및 시험 러너 대기 시간($180.0\,\text{s}$) 완전 일치

### 계측 결과 및 상태 구분

| 단계 | 계측 결과 | 상태 및 판정 |
|---|---|---|
| **AMCL 전역 위치 추정** | 127.0초 만에 공분산 수렴 및 Scan Match 검사 통과 | **성공 (127.0s < 180.0s)** |
| **추정 위치 오차** | 추정 포즈: $(0.31, 2.41, -1.60)$ $\to$ 위치 오차 $0.424\,\text{m}$, Yaw 오차 $0.031\,\text{rad}$ | **안정 범위 이내 수렴** |
| **AMCL 정지 및 SLAM 핸드오프** | AMCL 및 map_server 정상 종료, TF 중복 없음, SLAM Toolbox 기동 | **정상 전환 완료** |
| **Ready 게이트 해제** | `/auto_mapping/localization_ready` True 수신 | **게이트 정상 통과** |
| **AutoMapping 액션 수락** | Action Client 목표 수락 (`accepted = True`) | **액션 수락 완료** |
| **실제 주행** | 로봇이 프론티어를 향해 복도 주행 (**이동 변위 $2.394\,\text{m}$**) | **실제 자율 주행 확인** |
| **탐색 완료 및 자동 저장** | 액션 세션 제한 시간(60초) 만료로 `STATUS_ABORTED` 종료 | **탐색 미완료 (시간 만료)** |

> [!IMPORTANT]
> **구분 요약**:
> - 자동 위치 추정 $\to$ SLAM 핸드오프 $\to$ Ready 게이트 $\to$ 액션 수락 $\to$ 실주행($2.394\,\text{m}$) 단계는 **Gazebo 실환경에서 100% 실측 성공**하였습니다.
> - 다만 60초 액션 시간 내에 복잡 실내 환경의 전체 프론티어를 모두 소진하지 못하여, 탐색 완료 자동 저장은 발생하지 않았습니다. (지도를 별도 저장하거나 탐색 시간을 180초 이상 부여해야 자동 저장에 도달함).

---

## 8. 최종 산출물 파일 요약

1. `notebook/2026_11_04/05_실제주행_장애물자동맵핑검증/README.md`: 본 보고서
2. `notebook/2026_11_04/05_실제주행_장애물자동맵핑검증/code_changes.patch`: 01 대비 최소 수정 patch
3. `notebook/2026_11_04/05_실제주행_장애물자동맵핑검증/LIMO_COPY/`: 배포 가능한 수정 패키지 복사본
4. `experiments/gazebo_obstacle_mapping/logs/*.json`: 9개 실측 JSON 및 raw 로그
