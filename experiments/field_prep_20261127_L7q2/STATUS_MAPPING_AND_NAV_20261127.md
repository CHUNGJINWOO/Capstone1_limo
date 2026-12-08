# 자동 맵핑·저장 지도 자율주행 — 항목별 상태 (2026-11-27, D-11)

표기: **실차** = 물리 LIMO 에서 확인 / **bag** = 실차 기록 재생 / **시뮬** = 노트북 오프라인 S0(배포 계열 + 모의 센서) / **미검증**. 오늘 실차 접속·배포는 없었다.

## 1. 자동 맵핑

| 항목 | 상태 | 남은 일 |
|---|---|---|
| C2 LiDAR costmap | bag·시뮬 확인. 실차 미검증 | 7단계 배포·상자 대조(승인) |
| Depth 카메라 외부 파라미터 | 별도 수행. 정적 기록 성공 0회, TF 후보 도구만 준비 | 3~6단계(승인). SLAM 지도에는 영향 없음 |
| F4 ICP·Fixed2 | 배포 구성 그대로. C2 영향 없음(소스 검토). 기동 때 F4 입력 지연 래치가 시뮬에서 발생 | 실차에서 기동 래치 시각 기록 |
| SLAM Toolbox | **결함: 웹 맵핑 SLAM 이 원본 `/scan` 을 받는다**(설정 인자 이름 불일치). 시뮬 같은 2.88 m: 현장 설정 빔 수 오류 13·6,309셀, 수정 설정 0·11,920셀 | `*_scanfix_*` 설정 사용, START 직후 `scan_topic` 확인 |
| 장애물 기억 입장 검사 | 같은 이름 불일치로 꺼져 있음(`web_mapping_require_memory`). 기억 노드를 멈춰도 Agent·Watchdog 이 알아채지 않음(시뮬 1회) | 켤지 결정(검사 강화) |
| Frontier 탐색 | 배포본은 첫 목표에서 `UNKNOWN`(grant 유예 없음). v4/v4s 가 해결(시뮬) | v4s 배포(승인) |
| Nav2·A* | `NavfnPlanner use_astar: true`. RPP 충돌 감지 꺼짐, BackUp 은 Gate 가 0 처리 | 설정 변경은 비교 시험 후 |
| 웹 START·PAUSE·RESUME·SAVE·STOP | v4(Watchdog 완화판, 제외) 시뮬 31/31. **v4s(배포 Watchdog)는 첫 STALL_PENDING 에서 끝난다**(시뮬 5/5, 9~39 s) | 실차는 v4s |
| B안(PENDING 0 보류, r4) | 오프라인 후보. 노드 86/86, 걸림 4/4 래치, 맵핑 33~76 s. E2E·고장 시험 미실행. **실차 미승인** | [B안 문서](watchdog_b/DESIGN_AND_RESULTS.md) |
| 실시간 지도·위치 | 시뮬(map.json·PNG·pose) | 실차 확인 |
| 저장·검증·등록 | 시뮬. `map_saver_cli` 2 s 대기 실패가 드물게 발생(실차 계열 114회 중 3회, 시뮬 14회 중 2회) → 1회 재시도 | 큰 지도 저장 시간 측정 |
| UNKNOWN 지도 보존·복구 | v4/v4s 가 SLAM 유지, 로봇 CLI 저장 → RECONCILE(시뮬, 서버 상실). 배포본은 SLAM 종료 | pose graph 이어 그리기 없음 |
| 기동 | 시뮬 96회 중 13회 센서 timeout 래치(원인 미확정) | [기록](startup_latch/STARTUP_LATCH_RECORD.md) |
| 모터 구동 조건 | STM32 독립 정지·E-Stop **미검증** | 9단계 |

## 2. 저장 지도 자율주행
[기존 구현 조사](SAVED_MAP_NAV_SURVEY.md). 오프라인 dry-run 시뮬 22/22(`nav_dryrun01`). 지도 선택·로드, 층·구역, 초기 위치, AMCL 신뢰도, 클릭 목표, 임무·취소, 목적지 안내까지 코드가 있다. 실차를 막는 것: Agent 의 real 임무 거부(의도), 지도 VERIFIED 웹 경로 없음, dry-run 의 도메인 조건, STM32.

## 3. 안내자 웹
1·2 정상화 뒤(D-11). 외부 공개는 별도 승인.
