# 2026-11-03 노트북 작업물 — 기존 LIMO workspace 반영본

현재 요청에 맞는 파일은 **LIMO_COPY/ (공개본 미포함)** 안에만 모았다. 기존 로봇의 `capstone_ws`에 파일을 추가·교체하는 방식이며 별도 시험 workspace를 만들지 않는다.

```text
노트북 notebook/2026_11_03/LIMO_COPY/capstone_ws/
                             ↓ 파일 단위 병합
LIMO ~/capstone_ws/
```

- **LIMO_PATHS.md (공개본 미포함)**: 파일별 LIMO 대상 경로. 기존 파일 3개 교체, 새 파일 22개 추가.
- **RUN_ON_LIMO.md (공개본 미포함)**: 기존 `~/capstone_ws` 안에서 빌드·실행하는 명령.
- `LIMO_changes_only.zip`: LIMO_COPY와 같은 추가·수정 파일만 담은 압축본.
- `records/`: 비교·검증 기록. 로봇에 복사하지 않는다.

예전에 준비한 `src/` 5개 패키지와 `LIMO_trial_sources.zip`은 이전 방식의 보관본이다. **이번 반영에는 사용하지 않는다.** 기존 원본과 기록을 보존하기 위해 남겨 두었다. 이전 별도 workspace 안내는 records의 previous_separate_workspace 문서로 보존했고, 현재 실행 안내는 기존 workspace 기준으로 갱신했다.

## 반영 범위

- `limo_capstone`: RPP·BT 설정, 시험 launch, Python 설정 helper를 기존 패키지에 추가. setup.py는 XML 설치 항목, package.xml은 런타임 의존성을 보완한 수정본 제공.
- `m-explore-ros2/explore`: 기존 explore.cpp를 노트북 middle 수정본으로 교체. 원래 explore_lite 패키지와 상태 메시지를 사용.
- `limo_auto_mapping`, `limo_mapping_interfaces`: 아직 LIMO에 없는 새 Python Action 관련 필수 파일만 추가. 기존 LIMO의 SLAM/Nav2 YAML은 재사용.

드라이버·URDF·지도·기존 YAML·변경 없는 소스, 테스트 파일, build/install/log는 배치본에서 제외했다. 코드·설정 원본과 USB는 직접 수정하지 않았으며, 복사본으로만 준비했다. 실제 LIMO 반영과 주행 검증은 아직 수행하지 않았다. 최신 검증 내역은 `records/LIMO_COPY_VERIFICATION.json`에 기록한다.
