# 재검증 대상 표시 (2026-11-29) — 기존 기록은 수정·삭제하지 않았다

범위: `experiments/d5_*/runs/*/env.txt`가 있는 격리망 실행 542회(`analysis/reverify_scan.py` → `reverify_runs.tsv`에 실행별 표시,
요약 `reverify_scan.txt`). env.txt가 없는 실행(일부 Gazebo)은 목록에 없다. "전부 PASS"는 해당 실행의 점검 항목 기준이다.
아래 표시는 **기존 PASS를 그 설정이 켜진 구성의 근거로 쓰지 말라**는 뜻이며, 결과가 틀렸다는 판정이 아니다.

| 표시 | 꺼져 있던 것 | 실행(전부 PASS) | 다시 확인해야 하는 주장 |
|---|---|---|---|
| A `WATCHDOG_CHAIN_OFF` | 분산 Watchdog → Safety Gate 체인 | 286 (223, 그중 `linkobs` 124는 주행 없는 관측) | **Fleet 통합 PASS 전부**(T8m4·R2k7·J6r3·K7p2·R4m6): 서버 정지·재시작 뒤 재승인 흐름. 이전의 `func`·`failclosed`·`linkcut`·`netkill`·`edgerestart`·`sensorstop`·`gatekill`·`clock`·`intruder` |
| B `RESET_PEER_CHECK_OFF` | r12의 `reset_input_peer_topic`(이름 오류로 무시) | 256 (205) — 체인을 켠 모든 실행 | Safety Gate **해제 수락**에 관한 주장: `f1-stop-wdkill`, Gazebo secwd의 안전 해제. 정지 시간 자체는 이 설정과 직접 관련이 없다고 보지만 확인하지 않았다 |
| C `R12_OPT_IN_OFF` | `latch_safety_faults`·`latch_icp_degraded`·`stall_is_fault`·`block_resume_of_fault_goals`·`check_header_stamps`·`epoch_state_file`·`exclusive_cmd_vel_topic` 등(기본 꺼짐) | r12를 쓴 모든 실행(격리망·Gazebo) | 장애 래치·fault 임무 재개 차단·정체의 세대 변경·낡은 stamp 거부·외부 모터 토픽 발행자 감지. 현재의 해제 요구는 `require_operator_unlatch=true`에만 의존 |
| D `SECURITY_OFF` | SROS2 | 108 (62) | 보안 구성에서의 같은 동작 |
| E `CLOCK_EVIDENCE_OFF` | 시계 근거(`--assume-synced`) | 221 (133) | 시계 조건이 붙은 구성에서의 같은 동작 |
| F 오늘의 무효 항목 | — | `f1-fleet` 3항목 | `F1_RESULTS.md` |

그리고 위 모든 Safety Gate 결과는 r12 후보의 것이며 LIMO 배포 재구성본의 결과가 아니다(`P0_REPORT.md` §4).
`UNLATCH_OFF_INTENTIONAL`은 거부를 확인하려고 일부러 끈 SP1 시험이라 재검증 대상이 아니다.

공통 문서(`VALIDATION.md`) 반영은 제안으로 남긴다.
