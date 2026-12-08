# LIMO 실물 로봇 파일 복사 경로 안내 (04_장애물조건_자동맵핑검증)

본 배포본은 장애물 조건(복잡한 시작 위치, 인플레이션 영역 시작, 영구/임시 차단, 제자리 목표, 타임스탬프 기반 위치추정 불일치 카운트)에 대응하여 최소 수정된 파일만을 포함합니다.

## 대상 파일 목록 (총 3개 파일)

| 수정 파일 | 실물 로봇 대상 경로 | 주요 변경 내용 |
|---|---|---|
| `LIMO_COPY/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/frontier.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/frontier.py` | 시작 위치 인플레이션(cost>=99) 탈출 셀 탐색, `RobotInInflationError` 명시적 진단 예외, 복잡한 시작 출구 fallback 지원 |
| `LIMO_COPY/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/explorer.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/explorer.py` | 시작 초기 빈 후보 조기종료 유보(3회 확인), 인플레이션 영역 10초 대기/재평가, 제자리 Nav2 성공 감지 및 탐색 진전 제외, 일시 차단 쿨다운(10초) 및 영구 차단(2회 실패) 분리, 취소 진행 중 중복 목표 방지 |
| `LIMO_COPY/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/resume.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/resume.py` | 동일 scan 메시지의 빠른 반복 조회에 의한 불일치 카운트 중복 집계 방지 (`scan_stamp > last_mismatch_scan_stamp` 확인), 8회 연속 불일치 시 전역 재위치추정 트리거 |

## 파일 복사 명령 (PC -> LIMO)

```bash
# LIMO 로봇 IP가 192.168.1.XXX인 경우
scp -r LIMO_COPY/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/* agx@192.168.1.XXX:~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/
```

## LIMO 상 빌드 명령

```bash
cd ~/capstone_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select limo_auto_mapping --symlink-install
source install/setup.bash
```
