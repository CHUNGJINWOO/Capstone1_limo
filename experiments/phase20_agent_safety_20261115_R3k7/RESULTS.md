# Phase 2.0 — 조건부 Agent/Server 변경 및 검증 결과

**상태: 부분 구현, 전체 완료 아님. 실차 이동 및 운영 배포 승인 아님.** 실제 LIMO·Nav2·Gazebo·Gate는 실행하지 않았다. 다른 Journal을 쓰는 Agent 간 fencing, Nav2 token 강제 및 실제 Gate Attestation은 여전히 미구현이다.

## 변경

- `fleet_control/agent/limo_robot_agent/limo_robot_agent/core.py`: 변하지 않는 command 필드(요청 본문·robot/mission/owner/operation/boot 등)의 해시를 Journal에 기록하고 ID 재사용 시 차이를 감지해 지속적인 fail-closed로 처리한다. `attempt`는 재전송마다 달라 해시에 넣지 않는다. 이전 Journal의 해시 없는 이동 명령은 중복 ACK 재생을 보류한다. 실행 의도 예약은 기존 `RLock` 아래 다른 미종료 예약과 비교하고 파일·디렉터리 fsync/replace로 기록한다. 이 직렬화는 **하나의 AgentCore 프로세스에만 해당**한다. 빈 status에 의존하는 `_apply_recovery` 차단.
- `ros_adapter.py`: 실제 모드 및 명시적 sim이 아닌 모드에서 Gate Attestation 생산자가 없는 동안 snapshot의 이동 허가를 false로 보고하고 Goal 전송도 차단. 테스트의 명시적 `mode=sim, simulated=True`는 별도 검증 fixture이며 이 설정만으로 실제 하드웨어 격리가 보장되지는 않는다. 제출 직전 Journal intent 저장 후 Stage 3 재검사. 늦은 이전 record의 acceptance를 현 active에 덮어쓰지 않고 소유 handle에 한정한 best-effort cancel. 결과의 UUID·상태·source를 Journal에 저장한 뒤 terminal ACK 및 active 해제; 저장 실패면 reconciliation 유지.
- `safety_protocol.py`: 현재 시각이 만료 시각 이상이면 실행 불허. `ownership.py`: 기존 빈 status 기반 recovery를 `terminal_evidence_unavailable`로 거절. 인증된 terminal/소유권 증거 생산자와 검증기가 아직 없으므로 **현재 두 운영자 recovery API 모두 409로 차단**된다. 이는 완성된 복구 기능이 아니며 WEB/RMF 운영 흐름에 영향을 준다.
- `test_ros2_isolated_action.py`, `test_ros2_late_goal_reconciliation.py`, `test_server_agent_safety_e2e.py`: 기존 실제 entrypoint처럼 `on_command_meta`를 AgentCore에 연결. E2E fixture는 명시적 시뮬레이션 모드로 실행. 새 `test_phase20_*.py`는 별도의 부정·회귀 시험이다.

## 검증

| 사례 | 결과·범위 | 로그 |
|---|---|---|
| 새 서버/Journal 부정·동시 intent 검사 | PASS 5/5 | `verified_test_phase20_fail_closed.py.log` |
| Agent ROS stub·real 차단·의도/terminal 기록·stale callback·만료 | PASS 7/7 | `agent_stub_final3.log` |
| 실제 AgentCore를 별도 프로세스 SIGKILL 후 Journal 복원 | PASS 1건, handler는 ROS 대역 | `verified_sigkill_fencing.log` |
| 다른 Journal의 AgentCore 두 개 | **보안 FAIL**: 두 프로세스 모두 예약. 테스트의 `OK`는 결함 재현을 뜻함 | `verified_sigkill_fencing.log` |
| Agent·Server HTTP E2E | PASS 16/16, ROS stub + 합성 safety producer, 명시 sim | `final_actual_stub_e2e.log` |
| 빈 status recovery HTTP | PASS 1/1: 임시 Fleet HTTP 서버의 robot·mission 두 recovery 경로에서 각각 409 및 block 유지 | `verified_both_http_recovery.log` |
| SROS2 결합 | PASS 1개 시나리오: 실제 AgentCore/RosRobot·임시 Fleet 서버·실제 rclpy·모의 ActionServer의 지연 acceptance/terminal. 미인가 WEB Action/cancel/cmd_vel endpoint 거부 | `verified_sros_agent.log`, `verified_sros_web.log` |
| 다른 SROS 역할 | WEB/RMF/Explore/second의 미인가 test Action·cancel·cmd_vel 생성 거절 | `sros_summary.log`, `sros_*.log` |
| 실제 ROS Action | terminal 유실, 지연 acceptance timeout 각각 PASS (실제 Agent·임시 Fleet·모의 ActionServer, SROS 미활성) | `verified_ros_summary.log`, `verified_ros_*.log` |
| 기존 Safety Context | 타입 4/4, v1 5/5, sync 5/5, DB transaction 3/3 PASS | `recheck_test_safety_context*.log`, `recheck_test_db_transaction.py.log` |
| 기존 HTTP v1 | PASS 1/1 | `final_verified_test_safety_context_v1_http.py.log` |
| 기존 Agent 안전 stub | **FAIL**: 17개 실행에서 failure 8·error 8 (subtest 포함). 기존 fixture가 real 모드 실행 허가/기존 metadata 형식을 가정하는 등 정책과 충돌하며 전부 개별 원인을 확정하지 못함 | `verified_test_agent_safety_v1.py.log` |
| 기존 새 계약 회귀 | **FAIL**: 24개 중 failure 1·error 4, 기존 빈 status 복구 성공 가정이 새 409 정책과 충돌 | `verified_test_safety_context_v1_regression.py.log` |
| 기존 Recovery | **ERROR 11/14**, 나머지 3 PASS. 레거시 fixture의 safety_not_ready/lease 전제 불일치 | `isolated_final_test_recovery.py.log` |
| 기존 Ownership | **FAIL 0/2 이후 중단**; lease 없이 구 행동을 허용한다는 기존 전제와 충돌 | `isolated_final_test_ownership.py.log` |
| 기존 Dedupe | **FAIL/중단**: fixture가 같은 ID에 매번 새 timestamp를 넣어 본문 충돌을 유발하며, 서버 부분은 legacy safety 전제로 409 후 중단 | `isolated_final_test_dedupe.py.log` |
| 기존 R3/R4 재현 | R3 PASS, R4 **ERROR**: 구 fixture가 현재 필수 safety 필드 없이 mission 생성 | `reg_test_r3_r4_contract.py.log` |

처음 HTTP 시험은 sandbox 소켓 생성 제한으로 ERROR였다. 이후 loopback만 있는 별도 네트워크 namespace에서 재실행했다. `test_safety_context_v1_types.py`라는 잘못된 파일명 시도는 실행 ERROR이며 실제 `test_safety_context_types.py`를 별도로 실행했다. 실패 로그는 삭제하지 않았다.

SROS2 결합은 모의 서버와 Agent가 **같은 ROS context의 광범위 `/combined` 시험 enclave**를 공유한다(`combined_test_policy.xml`). 이는 Agent와 서버의 운영 enclave 분리를 검증하거나 배포할 정책이 아니다. `web` 비인가 probe는 실제 `navigate_to_pose` endpoint를 요청했고 endpoint 생성이 차단됐다. 테스트 개인키는 별도 `/tmp`에 생성했으며 저장소에는 넣지 않았다.

## 미완료·차단 조건

- 동일 Agent 인증정보의 비협조 프로세스 및 같은/다른 Journal의 별도 Agent fencing은 미구현; 다른 Journal의 실제 AgentCore 이중 예약이 재현됐다. 실제 Nav2에 token 강제를 주장하지 않는다.
- DB/Journal snapshot rollback 탐지, 실제 Gate 서명·challenge Attestation, 신뢰된 UUID별 외부 Goal 종료 증거, operation owner의 정식 생산자·프로토콜, 모든 Action 및 속도 명령 경로의 운영 SROS 권한은 미구현.
- WEB/RMF/Explore 역할을 실제 요청 API로 병행하는 시험, 실제 Agent와 모의 ROS 서버 결합 상태에서 전송 전/수락 전 SIGKILL, 실제 서버와 Agent의 별도 프로세스 fencing, 외부 Goal 종료 증거·DB rollback 통합 시험은 SKIP.
- 현재 recovery API는 승인된 terminal 증거가 아직 정의되지 않아 항상 차단된다. 운영자에게 이를 명확히 알리고 향후 증거 계약을 별도 구현해야 한다. 테스트 모드 선택이 실제 하드웨어와 격리됨을 코드만으로 증명하지 못한다.
- `DECISIONS.md`, Gate 및 Explore 운영 코드는 수정하지 않았다. 공통 문서 직접 변경은 보류하며 `COMMON_DOCUMENTS_PROPOSAL.md`에 제안만 남겼다.

## 재현

새 실험 폴더에 로그를 기록하며 `python3 fleet_control/tests/test_phase20_fail_closed.py`, `test_phase20_agent_stub.py`, `test_phase20_agent_sigkill.py`를 실행한다. HTTP/실제 ROS 시험은 network+mount namespace, 새 `/dev/shm`, loopback과 임시 포트 격리를 확인한 뒤 실행한다. ROS는 `/opt/ros/humble/setup.bash`, `CAPSTONE_PRIVATE_ROS_TEST=1`, `ROS_LOCALHOST_ONLY=1`과 임시 domain을 사용한다. SROS 재현에는 새 테스트 전용 keystore, `combined_test_policy.xml`, `ROS_SECURITY_ENABLE=true` 및 `ROS_SECURITY_STRATEGY=Enforce`가 필요하며 광범위 정책을 배포하지 않는다. 개인키를 저장소에 넣지 않는다.
