# 현장 웹·안내 거부 코드 대응표 (2026-11-30) — 코드 판독 기준, 실차에서 본 것 아님
**거부는 안전 동작이다. 검사를 끄거나 우회하지 않는다. 원인을 고치고, 안 되면 멈추고 기록한다. 움직임이 이상하면 물리 정지가 먼저.**

| 화면에 보이는 것 | 뜻 | 할 일 |
|---|---|---|
| 로봇 OFFLINE / `central_offline`(NOT_SENT) | 서버가 Agent·Central 보고를 못 받음 | 중계 2개·Agent 로그(`attach.log`, `agent.log`) 확인. 정지 요청은 전달 안 됨 → 물리 정지 |
| `lease_required` / 임무가 갑자기 취소 | 제어권 없음·만료 | 제어권 획득(TTL 300) 후 만료 전에 갱신 |
| `PROFILE_NO_DRIVE:real_no_drive` | 구동 없는 구성 | 정상. 주행은 모터 승인 뒤 `real_drive`로 재기동 |
| `PROFILE_SIM_MISMATCH` | Central이 sim 시계 설정 | 실차 설정(use_sim_time=false) 확인, 중단 |
| `EDGE_LINK_LOST`·`EDGE_BOOT_MISMATCH`·`EDGE_NOT_READY` | LIMO Edge 연결·세대 문제 | Tailscale·Edge launch 확인. Edge 재시작 뒤에는 새 arm |
| `NEW_GOAL_EVIDENCE:<항목>:<코드>` / `safety_evidence_not_ready` | clock·safety·watchdog 등 필수 증거 미충족 | 그 항목(시계 동기, Safety Gate, watchdog)을 LIMO에서 확인 |
| `CENTRAL_BLOCKED:…` | Central 센서 입력 문제 | `net_status.jsonl`·센서 토픽 확인 |
| `reconciliation_required` / `PREVIOUS_MISSION_OUTCOME_UNKNOWN` | 앞 이동의 결과 불명 | 새 명령 보류. 로봇 정지 확인 뒤 관리자 복구 절차(결과 기록) |
| `mapping_active` / `MAPPING_ACTIVE:…` | 맵핑 중·일시 정지 중 이동 불가 | 맵핑 STOP 확인 뒤 이동 |
| `map_view_stale` | 화면 지도와 Central 지도가 다름 | 새 지도 그림이 온 뒤 목표 다시 지정 |
| `op_in_progress` | 같은 요청 결과 대기 | 다시 누르지 말고 결과 확인 |
| SAVE `SAVED_NOT_REGISTERED` | 파일은 저장, 등록 실패 | 표시된 경로·사유 기록. 층 등록 확인 후 재시도 판단 |
| `MAP_VERIFICATION_NOT_REAL_SITE` | 실차인데 현장 승인 없음 | `FIELD_SITE_APPROVAL` 절차(측정→평가→승인) |
| 평가 `FAIL` / `INCONCLUSIVE` | 기준 미달·자료 부족(사유 표시) | 승인 불가. 사유대로 다시 측정. 숫자를 맞춰 넣지 않는다 |
| `MAP_VERIFICATION_ROBOT_MISMATCH` | 측정 파일의 robot_id 다름 | `robot_id`=서버·Central의 로봇 ID로 다시 평가 |
| `GATE_PERMIT_UNAVAILABLE` / `…MISMATCH` | 게이트가 허가 검사를 보고하지 않음 / arm의 허가와 선택 지도 다름 | V6 게이트인지 확인 / disarm 후 지도 선택·위치 확정·arm 다시 |
| 게이트 `MAP_PERMIT_REQUIRED`·`MISMATCH`·`ON_LIVE_MAP` | 게이트의 허가 거부 | 위와 같음. 실시간 지도에는 저장 지도 선택을 해제 |
| 안내 `operator_approval_required` | arm 없는 상태에서 서비스 시작 | 저장 지도 READY·arm 뒤 시작 |
| 안내 중지 `OPERATOR_LEASE_CHANGED` | 제어권 만료·변경(화면 숨김·닫힘 포함) | 화면을 보이게 두고 제어권·arm 확인 뒤 다시 시작 |
| 안내 `ROBOT_ON_OTHER_MAP`·`ROBOT_NOT_LOCALIZED` | 선택 지도·위치 확정 불일치 | 지도 적용·위치 확정 다시 |
| 정지 "확인 안 됨"(`UNCONFIRMED`) | 게이트 정지 증거 없음 | **물리 정지**, 로그 보존, 재시작 판단 전 원인 확인 |

기록: 거부 화면 캡처와 시각을 남기고, 끝나면 `collect_web_evidence.py`와 `fetch_results.sh`로 자료를 회수한다(업로드 금지).
