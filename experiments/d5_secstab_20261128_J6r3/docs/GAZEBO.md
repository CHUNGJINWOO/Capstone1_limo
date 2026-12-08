# 보안 + 분산 Watchdog 후보의 Gazebo 통합 (2026-11-28, SIMULATION)

실행기 `tests/gazebo/run_gazebo_secwd.sh`: Edge netns(Gazebo Office 월드 LIMO, 중계, 설치본 Motion Watchdog, Safety Gate r12, C++ Edge
Gate, `central_net`) + 격리 Central 그래프 + Fleet Server·Agent(하트비트 출처). 로봇 안 DDS는 SROS2 Enforce, 링크 역할은 자기 enclave와
`secure_exec`.

**한계:** Gazebo 브리지·보조 노드는 시뮬레이션 전용 enclave `/d5/sim`(모든 topic 허용)을 쓴다. 이 실행으로 접근 통제를 판정하지 않는다
(접근 통제는 가상망 시험). Edge와 `central_net`은 같은 netns의 loopback이라 링크 분할·대역은 시험하지 않는다. 목표·승인은 Central
게이트에 직접 요청했다(웹 임무 경로는 가상망 `fleet` 36/36).

## 결과
| run | 내용 | 설정 | 판정 |
|---|---|---|---|
| gz01 | 탐색 맵핑 → 일시정지·저장·덮어쓰기 거부·재개·정지·최종 저장 | base | **18/19** — FAIL `frontier_goals_through_gate` |
| gz05 | 저장 지도 재로드(미지 보존) → AMCL → 전방·후방 목표 → 이동 중 취소 | o6 + Omni | **18/18** |
| gz08 | 이동 중 중계 종료·Agent 종료 → 정지 → 로컬 reset → 새 승인 → 이동 → 취소 | o6 + Omni | **19/19** |
| gz04 | gz05와 같은 단계, 기본 nav 설정 | base | 12/15 — 후방 목표에서 `FAILSAFE_ICP_DEGRADED` |

- **기동·종료:** 모든 실행에서 이 실행의 잔류 프로세스 0(`LEAK_CHECK=0`). 종료 중 충돌이 보안 구성에서 반복됐다(`STARTUP_AND_CRASHES.md`).
- **센서·위치추정:** 정지 상태 오차 0.013 m, 전방 목표 후 0.028 m, 후방 목표 후 0.106 m(허용 0.12 m에 가깝다).
- **목표 이동·취소:** 전방 0.51 m, 후방 1.07 m 이동. 취소 후 명령 0까지 21 ms, 1 s 뒤 GT 정지.
- **장애 주입:** 중계 종료 331 ms, Agent 종료 496 ms 안에 최종 출력 0, 1 s 뒤 GT 이동 0.
- **재구동 차단:** 장애 복구 12 s 동안 비영 0. Edge Gate는 `LINK_LOST`로 **래치**되며 LIMO 앞 운영자 신원의 로컬 reset으로만 풀린다.
  reset만으로는 움직이지 않았고, 새 승인·새 목표 뒤에만 이동했다. Central에는 reset 권한이 없다.
- **지도 저장·재로드:** gz01 저장본(해시 `690f8023d970fcf7`)을 gz05·gz08에서 새 Gazebo에 재로드. 미지 49,958셀 보존.
- **Watchdog:** 맵핑 154 s 동안 `MOTION_AUTHORIZED` 유지(게이트가 소유한 Frontier 목표를 외부 목표로 오판하지 않음).
  Edge Gate 출력 비영 4,415건이 최종 출력까지 같은 수로 전달됐다.

## 미해결
- **Frontier:** 성공 0(`FRONTIER_PREEMPTED` 23, `FRONTIER_NO_SAFE_APPROACH` 14, `PATH_THROUGH_UNKNOWN` 4, 진행 중 1). 탐색으로 알려진
  셀은 3,340 → 23,048, GT 9.91 m 이동. 이전 안정화의 미해결 항목과 같은 판정이며 해소하지 않았다.
- 기본 nav 설정의 후방 목표(gz04)와 `o6`·Omni는 시험 설정이다. **실차 기본값을 바꾸지 않았다.**
- 한 번의 실행 안에서 맵핑 → 주행 → 장애까지 이어 가는 전체 흐름은 통과한 적이 없다(단계별 새 실행).
- 각 단계 1회. 반복 분포 없음.

## 무효·실패 원본
gz02(시험이 시작 전에 위치추정을 요구 — 무효), gz03(원점 시작에 맞지 않는 시나리오, 앞 12항목만 유효), gz06(복구 조건 코드 결함),
gz07(로컬 reset 단계 없음 — 래치 확인). 각 폴더의 `NOTE.txt`·`INVALID.txt`.
