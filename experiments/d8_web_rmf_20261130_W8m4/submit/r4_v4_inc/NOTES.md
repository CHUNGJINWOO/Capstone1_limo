# V4 기준 증분 패치 (core01 실패 4개 묶음 + REAL_SITE 결정) — 시험 전
기준: 2026-11-30 core01 시점의 V4(`base_v4.sha256`). 적용: V4 루트에서 `patch -p1 --fuzz=0`, product → tests. 게이트·central·tests/ 는 바꾸지 않는다.

## core01 실패의 원인(모두 시험 쪽, 코드 판독 + core_r3_01 로그)
| 시험 | 원인 | 고친 내용 |
|---|---|---|
| mission_types `new_mapping_still_needs…`(409) | 같은 시험 앞부분의 SAVED_MAP 보고(armed)로 disarm 확인 대기가 걸린 상태에서 대조를 했다. **정상 조건의 시작은 막히지 않는다**: 같은 로그의 `new_mapping_without_a_registry` 두 시험이 `mapping_start` 202 줄을 통과한 뒤 다음 줄에서 실패 | 대기 상태가 유지되는지 단언하고, armed=False 확인 → 새 arm 뒤 202를 대조 |
| mission_types `without_a_registry`·`registry_is_lost` | 맵핑 요청 뒤에 선택을 시험해 `mapping_active`가 먼저 나옴(거부는 됨) | 선택 거부 확인을 맵핑 요청 앞으로 |
| s1_map_boundary `registry_lost…` | 실시간 지도로 바꾼 뒤 새 그림이 없어 `map_view_stale`(거부는 됨) | disarm 해제 확인 → 새 arm → 새 그림 뒤에 저장소 상실 사유를 확인 |
| web_contract `stale_picture…` | 실시간 지도 버전 `v2`는 게이트가 만들지 않는 값(항상 `live`) | 게이트 재시작(slam-cs-2/live)으로 바꿔 이전 그림 거부 → 새 그림 뒤 201 |
| d8_ui 지도 상태 | 기대값이 옛 화면. 현재 화면은 미확인 적용·위치추정을 통과로 표시하지 않음 | 기대 [F,T,F,F]와 문구 확인 |

## 제품 변경(작음)
- `field` scope 폐기. **실차·환경 미확인의 저장 지도 주행은 검증 자료 값과 무관하게 거부**(`MAP_VERIFICATION_NOT_REAL_SITE`). REAL_SITE의 장소·로봇·정책·지도 신원 대조는 M1.
- **단일 구성은 Agent의 sim 자기 보고를 믿지 않고 실차로 본다.** 결과: M1 전까지 단일 구성에서는 저장 지도 불러오기·주행이 제품 설정으로 열리지 않는다(신규 맵핑은 영향 없음). 시험만 시험 파일에서 판정을 바꾼다. 분산 구성은 게이트 프로파일(mock·gazebo·development)만 비실차이며, 이 값은 Agent가 전달한다(서버의 독립 확인 아님).

## 한계
- 단위시험 전. V4 `run_core_tests.sh`에는 `test_d5_v3_evidence`·`test_d5_v3_profile`·`test_d5_v3_ui_status.cjs`가 없다(추가 권장).
- 단일 구성 기존 후보 시험(예: `test_safety_context_v1` 계열)은 reg03에서 시험 파일의 합성 Registry·시뮬 지정이 필요할 것으로 예상(미확인).
