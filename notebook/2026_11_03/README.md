# 2026-11-03 노트북 작업물 — 기존 파일을 유지하는 추가 전용 시험본

현재 사용할 것은 **[LIMO_COPY/](LIMO_COPY/)** 또는 **LIMO_add_only.zip (공개본 미포함)**이다. 기존 LIMO workspace 안에 새 패키지만 추가한다. 기존 파일 교체는 0개다.

```text
노트북: LIMO_COPY/capstone_ws/src/<새 패키지>/...
LIMO:   ~/capstone_ws/src/<새 패키지>/...
```

## setup.py 이름이 같아도 되는 이유

setup.py는 패키지별 고정 파일명이며, 전체 경로가 다르면 충돌하지 않는다.

```text
~/capstone_ws/src/limo_capstone/setup.py        ← 기존 파일 유지
~/capstone_ws/src/limo_onboard_trials/setup.py  ← 새 패키지에 추가
~/capstone_ws/src/limo_auto_mapping/setup.py    ← 새 패키지에 추가
```

setup_trial.py로 이름만 바꾸는 방식은 사용하지 않는다. 기존 setup.py에 XML 설치 항목을 넣는 대신, 시험 패키지의 setup.py가 자기 폴더에 있는 새 설정과 XML을 설치한다. middle도 기존 explore.cpp를 바꾸지 않고 별도 이름의 탐색 노드를 실행한다.

## 어디를 확인하나요?

- LIMO_파일_복사경로.txt (공개본 미포함): 파일별 노트북 위치와 LIMO 대상 경로.
- [LIMO_PATHS.md](LIMO_PATHS.md): 폴더 대응과 현재 추가 전용 배치 기준.
- [RUN_ON_LIMO.md](RUN_ON_LIMO.md): 기존 ~/capstone_ws에서 새 패키지만 빌드·실행.
- records: 이전 안내·비교·검증 기록. 로봇에 복사하지 않는다.

## 추가하는 패키지 5개

| 새 폴더 | 역할 |
|---|---|
| limo_auto_mapping | 새 Python 자동 맵핑 Action·탐색기 |
| limo_mapping_interfaces | 새 Action 정의 |
| limo_onboard_trials | Python 시험 launch, RPP·BT 설정과 설치 파일 |
| limo_mapping_explore | 기존 C++ middle 수정본을 별도 패키지로 복사 |
| limo_mapping_explore_msgs | middle 복사본이 사용하는 상태 메시지 |

기존 LIMO 패키지와 이름이 겹치지 않는다. 필수 소스·설정·빌드 메타데이터만 전달하며, 지도·드라이버·URDF·build/install/log·검사 기록은 포함하지 않는다. C++ 탐색기 복사본이 빌드하는 데 필요한 소스와 헤더는 함께 들어 있다.

**앞서 안내한 기존 3개 파일 교체 방식은 철회했다.** 이전 배치본은 records/previous_replace_existing_payload와 관련 기록으로 보존했다. 이전 LIMO_trial_sources.zip, src 폴더도 참고 보관본이며 현재 복사 대상으로 안내하지 않는다.

이전 교체본을 이미 LIMO에 반영했다면 백업 또는 USB 원본의 limo_capstone/setup.py, limo_capstone/package.xml, m-explore-ros2/explore/src/explore.cpp를 복구한 후 새 패키지 방식으로 시험한다. 이번 배치본은 그 기존 파일을 덮어쓰지 않는다.

노트북과 USB 원본은 직접 수정하지 않았다. 실제 LIMO 복사·빌드·주행 시험은 아직 하지 않았으며 현재 검증 결과는 records/LIMO_COPY_VERIFICATION.json에 기록한다.
