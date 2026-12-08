# B안 — STALL_PENDING '출력 0 보류' (2026-11-27)

**상태: 오프라인 개발·검증 승인. 실차 적용과 안전 조건 완화는 승인되지 않았다.** 파라미터 `pending_hold` 기본값은 꺼짐이며, 꺼 두면 배포본과 같은 동작이다.

## 1. Watchdog 판 구분

| 판 | `motion_watchdog.py` sha256 | `STALL_PENDING` 동작 | 이 판을 쓴 시험 |
|---|---|---|---|
| 배포본 (v4s 도 동일) | `7a89a532` | 첫 PENDING 에 FAILSAFE | `scanfix01·04`, `v4s_first01`, `results_node_deployed_01` |
| v3·v4 후보 (**제외**) | `95228ff1` | 1회 ≤0.5 s, 5 s 누적 ≤2 s 동안 **명령 통과** | `v3c2_*`, `v4c2_motor_e2e_01`, `hold01~03`, `resume01`, `stall_v3_*` |
| B r2 (v5b) | `caa90491` + `pending_hold` `8e91014d` | 0 보류, 조건부 재개 | `results_node_04`, `b01_*` |
| B r3 (v5c) | `695310e0` + `8178c3fa` | r2 + 해제 뒤 진전 시한 | `results_node_05_r3`, `b02_stall*`, `b02_first*` |
| **B r4 (v5d, 현재 후보)** | `695310e0` + `ed073c5f` | r3 + 잡음에 강한 진전 판정 | `results_node_06_r4`, `b03_*` |

야간(11/26~27) 시험의 Agent·Watchdog 은 이 표와 다른 야간 후보(2 s 용인)였다.

바뀐 파일: `motion_watchdog.py`(패치 `motion_watchdog.pending_hold.patch` 계열), 새 `pending_hold.py`, `mapping_worker.py`(v4 + 사유 문구), `ros_adapter.py`(v4). launch 인자 `watchdog_pending_hold` 는 [별도 overlay](../robot/pending_hold_launch/)로만 추가한다. Safety Gate·Arbiter·서버는 바꾸지 않았다.

## 2. 규칙 (r4)

**보류 진입**: 허가 상태에서 유효한 `STALL_PENDING`(래치 아님·`cmd_blocked` False·Gate 세대 불변)을 받으면 그 콜백에서 0 을 낸다. 보류 중에는 어떤 입력도 전달하지 않는다. trip 이 아니므로 서버 모드·세션·SLAM 은 유지된다.

**재개 (모두 충족)**
1. 보류 시작 뒤 0.3 s 이상 0 출력
2. 보류 뒤 받은 Gate `NORMAL` 이 연속 0.3 s·3건 이상, 마지막 것이 0.5 s 이내
3. heartbeat·운용 모드·속도 동기 메시지가 **보류 뒤에 다시 도착**
4. 다른 고장 없음(Agent·Gate 신선도·입력 배타성·모드 MAPPING/NAVIGATION·Nav2 서버·목표 소유)
5. 재개 뒤 0.15 s(보류 중 목표가 바뀌었으면 1.2 s) 동안 입력 폐기

**정지 래치** (FAILSAFE → trip → 서버 FAULT, 출력 0 고정)

| 사유 | 조건 |
|---|---|
| `PERSISTED` | 0 을 내는데도 PENDING 0.4 s 지속 |
| `HOLD_TIMEOUT` | 2 s 안에 재개 못 함 |
| `REPEATED` | 30 s 안 5번째 PENDING |
| `NO_PROGRESS` | 직전 재개 뒤 5 cm 미만 진전으로 3회 연속 |
| `NO_PROGRESS_AFTER_RESUME` | 재개 뒤 0 아닌 명령 8 s 전달 동안 5 cm 미만 진전 |
| `BUDGET` | 한 허가 구간 40회 초과 |
| `FAULT_DURING_HOLD` | 보류 중 Gate 래치·stale·세대 변경·통신 단절·자기 정지 |

진전 = Gate 의 LiDAR 추정 속도가 0.05 m/s 이상인 표본이 연속 3개 이상일 때만 적분.

**해제**: 래치보다 새 revision 의 운영자 `IDLE` 허가, 또는 Watchdog 재시작. 조건이 회복돼도 스스로 풀리지 않는다.

## 3. 노드 수준 시험 (`test_watchdog_node.py`, 합성 Gate·Agent·Nav2, 격리 Domain)

r4 86/86. 20·100·500 ms, 지속, 반복, 무진행, Gate 종료·재시작·침묵, 센서 노후화, heartbeat·모드 동기 단절, 목표 교체, Watchdog SIGSTOP 중 쌓인 명령, 서버 FAULT, 회전 전용 걸림, 속도 잡음, 기능 꺼짐(배포 동작).
20·100 ms: 0 출력까지 약 1~2 ms(노트북), 첫 재전달 0.53~0.59 s. 500 ms: 래치.

## 4. 시험에서 찾아 고친 결함

| 판 | 발견 | 수정 |
|---|---|---|
| r1 | 통신이 끊겨도 1.5 s 신선도 안에서는 재개됨(노드 시험) | 보류 뒤 허가 메시지 재수신 요구 |
| r2 | 걸린 채 Nav2 가 회전 명령만 내면 Gate 가 감지 못 해 12 s 간 명령 지속, 해제 뒤 자동 이동(통합 시뮬 `b01_stall2`) | 해제 뒤 진전 시한 |
| r3 | 정지 중 속도 잡음(≤0.05 m/s)이 5 cm 로 적분돼 시한이 무력(통합 시뮬 `b02_stall2`) | 문턱 0.05 + 연속 3표본 |

## 5. 한계

- **0 명령 발행을 확인한 것이며 실제 모터 정지는 별개다.** STM32 독립 정지 미검증. 시뮬의 모의 Base timeout 은 실차 기능이 아니다.
- 배포본과 비교해 **자동 재개가 생긴다**(완화). 첫 PENDING 에 영구 정지하던 것이 조건부 재개로 바뀐다.
- Gate 는 선속도 명령 0.075 m/s 이상에서만 걸림을 본다. PENDING 이 한 번도 없는 회전 전용 걸림은 배포본·B안 모두 감지하지 못한다.
- B안은 PENDING 때 명령을 끊으므로 Gate 의 1.5 s 정체 래치가 성립하지 않는다. Watchdog 의 무진행 규칙이 대신한다.
- 문턱값(0.05 m/s, 8 s, 30 s/5회 등)은 시뮬에서 정한 것이며 실차 측정이 없다.

## 6. 통합 시뮬 결과

환경: 노트북 오프라인 S0(배포 계열 + 모의 센서) + C2 + scanfix + LiDAR 광선 수 변동 + `pending_hold`. 결과 폴더 `offline_s0/results/`.

### 고장 없는 자동 맵핑 (첫 정지까지)

| 판 | 실행 | 끝난 시각·거리 | PENDING / 재개 | 종료 사유 |
|---|---|---|---|---|
| 배포 Watchdog(비교) | 5 | 9~39 s, 0.01~3.7 m | 1 / 0 | 첫 PENDING |
| r2 | `b01_first/r2` | 141 s, 8.2 m | 8 / 7 | REPEATED |
| r2 | `b01_first/r3` | 182 s, 12.5 m | 13 / 12 | REPEATED |
| r4 | `b03_first/r1` | 76 s, 5.5 m | 5 / 5 | NO_PROGRESS_AFTER_RESUME (**실제 정지인지 오탐인지 미확인** — 위치 기록 없음) |
| r4 | `b03_first/r2` | 33 s, 0.7 m | 5 / 4 | REPEATED |

`b01_first/r1` 은 시험 스크립트 오류로 무효. **어느 판도 한 층 전체를 이어서 맵핑할 수준은 아니다.** 재개 약 0.55 s 뒤의 두 번째 PENDING(진전 0)이 반복 한도를 빨리 채운다(재출발 때 속도 명령이 바로 복귀하는 영향으로 추정, 미확인).

### 바퀴 걸림 주입 (12 s)

| 판 | 결과 |
|---|---|
| r2 | 1회 래치(구동 명령 합 약 0.4 s). 1회 **래치 실패**: 회전 명령 지속, 해제 뒤 자동 이동 |
| r3 | 1회 무효(스크립트), 1회 **래치 실패**(속도 잡음), 2회 래치 |
| r4 `b03_stall1~4` | **4/4 래치**, 해제 뒤 이동 0 m, PAUSE→SAVE 등록 성공. 직진 명령은 0.7~2.5 s 에 끝남. 회전 명령은 1.6·10.7·9.7·9.2 s 까지(시한 래치) |

### 그 밖
- r2: E2E 29/31(탐색 중 REPEATED 래치 → RESUME 거부, 설계상 동작), 보류 Depth·LiDAR 11/11.
- **r4 의 E2E·보류·결함 주입은 실행하지 않았다**(E2E 는 시작 직후 작업 마무리로 중단). r4 의 통합 검증 범위는 위 맵핑 2회와 걸림 4회, 노드 시험 86/86 이다.
- 재실행: `cd offline_s0 && ./s0_b4_batch.sh` (결과 이름 `b03_*` 가 이미 있으므로 접두를 새로 바꾼 사본으로 실행).
