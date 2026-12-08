# D1 자연 발생 1건(V4 Gazebo 맵핑 m3) — 저장 기록의 읽기 전용 분석 (R9x2, 2026-11-30)
자료: `d9_integ_v4_20261130_J3r8/runs/m3_o6_p1_20261130/central_map.log`, 같은 실행의 `candidate/central/runs/m3_o6_p1_20261130-map/ros/*/launch.log`, `journalctl -k`. 새 시험 없음.

| 시각(epoch) | 사건 | 출처 |
|---|---|---|
| 1796010646.181 | 그래프의 rclcpp 노드들이 첫 SIGINT 수신(`signal_handler(SIGINT/SIGTERM)`) | central_map.log 328~362행 |
| …646.3043 | tf_audit-2 정상 종료 → 수명 정책이 "주행 묶음 종료" | launch.log 21행, central_map.log 391행 |
| …646.3161~.3248 | launch가 drive 묶음에 SIGINT 재전송(lifecycle_manager … controller_server) | launch.log 23~33행 |
| **…646.3268151** | launch: `sending signal 'SIGINT' to process[python3-5]`(Gate, pid 386442) | launch.log 34행 |
| **…646.327030** | 커널: `traps: python3[386527] general protection fault ip:7588f990dd08 sp:7588f7dfd580 … librmw_fastrtps_shared_cpp.so[7588f98d9000+43000]` | journalctl -k |
| …646.4144 | launch: python3-5 exit code −11 | launch.log 54행 |

1. **k12a와 같은 지점인가 — 같다.** ip−매핑 시작 = 0x34d08(k12a·과거 10건과 동일) → `__rmw_trigger_guard_condition+0x8`(`tools/uafwatch_symbolize.py ktrap`). 스택 포인터 하위 12비트 `d580`도 과거 11건과 같다(같은 얕은 호출 깊이의 스레드). 유형은 GPF(k12a와 같음).
2. **PID 386527과 Gate의 관계 — 직접 확인 불가(UNKNOWN), 강하게 일관.** 커널 trap은 스레드 ID를 보고한다. Gate의 프로세스 ID는 386442이고 386527은 그보다 85 큰 값(Gate가 뜬 뒤 만들어진 스레드 범위)이다. 이 실행에서 −11로 죽은 python3는 Gate 하나뿐이고(launch.log), trap 87 ms 뒤에 launch가 그 종료를 기록했다. /proc 기록이 남아 있지 않아 TID→프로세스 대응을 증명하지는 못한다.
3. **SIGINT 두 번 — 확인.** 첫 번째는 프로세스 그룹 신호(…646.181, Gate 자신은 로그를 남기지 않지만 같은 그룹의 다른 노드 11개가 같은 ms에 수신). 두 번째는 launch의 개별 전송(…646.3268)이고, 그 원인은 V3 수명 정책이다: `candidate/launch/lifecycle_policy.py:77-78`이 prereq/drive 프로세스 종료를 보면 `EmitEvent(ShutdownProcess(process_matcher=is_drive))`를 내고, 로그도 "tf_audit-2 종료 → 주행 묶음 종료 → sending signal" 순서다. 두 번째 전송 **0.2 ms 뒤**에 trap(k12a는 0.64 ms 뒤).
   → "두 번째 SIGINT가 rclpy 지연 신호 스레드를 깨우고, 그 스레드가 무효한 SIGINT 가드 컨디션을 trigger한다"는 기존 가설과 맞는다. 첫 신호 뒤 146 ms 시점(k12a 141 ms)이라 Gate는 정리·인터프리터 종료 단계에 있었을 것이다(단계 자체는 미관측).
4. 남는 불확실성: 충돌 순간의 역추적 없음. 가드 컨디션이 어떤 경로로 무효가 됐는지(배열 해제 / impl 해제 / 등록 해제 누락) 미구분. V4 Gate의 main은 V3e와 글자 단위로 같다(diff 없음).

판정: D1 = "V4 종료 과정에서 자연 발생 1회(m3), 원인은 유력한 가설, 수정 효과 NOT VERIFIED". 빈도는 계산하지 않는다(1/1).
