# Gate 기동 래치 기록 (2026-11-27) — 원인 미확정, 우회 없음

범위: 노트북 오프라인 시뮬 S0 스택(Domain 231, 감독기 + 실차 통합 launch, 센서만 시뮬)의 로그 96개 run 을 읽기 전용으로 집계. **실차 데이터 아님.** 도구: [analyze_startup_latch.py](analyze_startup_latch.py), 결과: `startup_latch_runs_02.json`(`_01` 은 분류 기준이 느슨했던 첫 집계, 보존).

## 판정 구조(배포본 소스 확인)

- `stall_detector_node` 는 INITIALIZING 에서 필수 입력이 0.5 s 연속 정상이면 NORMAL 로 무장한다. 30 s 안에 못 하면 STARTUP TIMEOUT.
- 무장 뒤에는 scan·LiDAR odom·wheel odom·추정 odom·Depth 중 **하나라도 0.38 s 를 넘게 끊기면 즉시 FAILSAFE_SENSOR_TIMEOUT 래치**(`sensor_timeout_sec` 0.38, `odom_timeout_sec` 0 → 같은 값).
- v3 감독 설정에는 웹 Gate reset 이 없다. 래치되면 스택 재기동이 복구 방법이다.

## 재현 결과

기동 래치 = 감독기가 agent 를 ready 로 보고하기 **전**의 최초 FAILSAFE.

| 구분 | 횟수 | 시점 | 끊긴 입력 |
|---|---:|---|---|
| Agent 프로세스 시작 직후 | 11 | agent start 뒤 1.0~4.4 s (Gate 초기화 뒤 16~19 s) | scan, LiDAR odom, 추정 odom 조합(1회는 Depth 동반) |
| 무장 직후 | 2 | Gate 초기화 뒤 3.2·3.5 s (watchdog·agent 시작 전) | 추정 odom 만 |
| **합계** | **13 / 96** | | |

agent ready 이후의 FAILSAFE 13회는 고장 주입 시험 구간과 섞여 있어 세지 않았다. 일부가 우연한 래치일 가능성은 남는다.

재현 조건: `offline_s0` 에서 `./s0_fresh.sh <새 이름> --nav2-c2 [--agent-overlay …]`. 실패하면 최대 3회 새 run 으로 올린다. C2 유무와 무관하게 발생(A/B: C2 없음에서 1회).

## 원인 — 추정(미확인)

대부분이 watchdog·agent 가 새 DDS 참여자로 들어오는 직후 몇 초에 몰려 있다. 새 프로세스 기동의 CPU 부하나 DDS discovery 지연으로 센서·odom 콜백 간격이 한 번 0.38 s 를 넘는다는 가설과 맞는다. CPU·DDS 추적, 토픽 도착 간격 측정은 하지 않았으므로 원인으로 확정하지 않는다. 노트북 결과라 LIMO 의 빈도는 알 수 없다.

## 현장 처리(우회 금지)

1. 기동 뒤 agent 가 online 이 되고 **30 s** 지난 시점의 Gate `state`·`fault_code`·`fault_latched` 를 확인·기록한다.
2. 래치면: 상태와 stack 로그, 감독기 이벤트 시각을 저장(노트북에도 사본) → 맵핑 START 를 하지 않는다 → 스택 정지 후 재기동(**재기동도 승인 대상**).
3. 연속 2회 래치면 반복하지 않고 중단해 로그를 분석한다.
4. timeout 확대, 자동 reset, Gate 검사 비활성화는 하지 않는다.

## 이후 검토 후보(미구현·승인 필요)

- 감독 순서를 바꿔 watchdog·agent 를 먼저 올린 뒤 Gate 가 무장하게 하거나, 전체 참여자 준비 뒤 무장. 안전 구성 변경이므로 별도 설계·시험이 필요하다.
- 래치 직전 센서·odom 도착 간격과 CPU 사용률을 함께 기록해 가설을 확인.
