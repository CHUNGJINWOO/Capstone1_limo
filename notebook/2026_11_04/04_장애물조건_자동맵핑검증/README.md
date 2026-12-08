# LIMO 장애물 조건 자동 맵핑 검증 및 최소 수정 배포본

## 1. 개요
본 디렉터리는 다양한 장애물 환경(장애물 밀집 시작, 인플레이션 영역 시작, 영구/임시 통로 차단, 제자리 목표, C103 유리 강의실 센서 한계, 재위치 추정 타임스탬프 불일치 추적 등)에서 LIMO Python 자동 맵핑 알고리즘을 Gazebo Fortress 및 단위/통합 시험으로 검증하고, 재현된 결함을 최소한으로 수정한 결과를 정리한 배포본입니다.

## 2. 디렉터리 구성
```
04_장애물조건_자동맵핑검증/
├── README.md                          # 본 안내서
├── 장애물조건_자동맵핑_검증보고서.md     # 종합 기술 검증 보고서
├── LIMO_PATHS.md                      # LIMO 실물 복사 경로 및 설치 가이드
├── LIMO_파일_복사경로.txt             # 단일 텍스트 복사 목록
├── LIMO_COPY/                         # LIMO 로봇에 배포할 수정된 소스 (3개 파일)
│   └── capstone_ws/src/limo_auto_mapping/limo_auto_mapping/
│       ├── frontier.py
│       ├── explorer.py
│       └── resume.py
└── records/                           # 원본 시험 결과 및 재현 에셋
    ├── logs/                          # 원본 raw log 및 정형 JSON
    │   ├── baseline_reproduction.raw.log
    │   ├── baseline_reproduction.json
    │   ├── conditions_verification.raw.log
    │   ├── conditions_verification.json
    │   ├── repetitions_verification.raw.log
    │   └── repetitions_verification.json
    ├── diffs/                         # 배포본 대비 diff 파일
    │   ├── baseline_vs_fixed.diff
    │   ├── frontier.py.diff
    │   ├── explorer.py.diff
    │   └── resume.py.diff
    ├── worlds/                        # Gazebo C103 유리 강의실 SDF 월드
    │   ├── c103_glass_normal.sdf
    │   ├── c103_glass_invisible.sdf
    │   └── c103_glass_intermittent.sdf
    └── scripts/                       # 검증에 사용된 자동화 시험 스크립트
        ├── test_reproduction_suite.py
        ├── run_all_conditions_verification.py
        ├── run_repetitions.py
        ├── verify_glass_scan.py
        └── glass_sensor_filter.py
```

## 3. 핵심 변경 요약
1. **`frontier.py`**:
   - 로봇이 장애물 인플레이션(cost >= 99)에 있을 때 반경 0.35m 내 탈출 셀을 우선 탐색하고, 탈출 불가능 시 `RobotInInflationError`를 발생시켜 진단 정보를 명확히 제공.
   - 복잡한 시작 영역에서 경계가 잘게 쪼개진 경우 `allow_fallback=True`로 최대 조각을 목표로 채택해 시작 직후 탐색 조기 종료 방지.
2. **`explorer.py`**:
   - 시작 직후 5초간 costmap 갱신 대기 및 연속 3회 빈 후보 확인 전까지 조기 완료 유보.
   - 인플레이션 영역 감지 시 즉시 에러 대신 최대 10초간 대기 및 재평가 수행.
   - 로봇 이동 변위가 0.05m 미만인 Nav2 제자리 성공은 탐색 진전으로 인정하지 않고 쿨다운 제외 처리.
   - 일시적 통로 차단(1회 실패)은 10초 쿨다운 후 재평가 허용, 2회 이상 연속 실패 시에만 영구 차단으로 제외하여 무한 루프 방지 및 부분 완료 정상 보고.
   - 취소 진행 중(`canceling=True`) 신규 목표 중복 발행 원천 차단.
3. **`resume.py`**:
   - 스캔 불일치 횟수(`mismatch_count`)를 동일 메시지의 단순 루프 반복이 아닌 새로운 LaserScan 타임스탬프(`scan_stamp > last_mismatch_scan_stamp`) 기준으로만 집계.
   - 8회 연속 불일치 시 전역 재위치 추정 트리거.

