# LIMO 복사 경로 — 05_실제주행_장애물자동맵핑검증

이 폴더는 Gazebo 실시간 시뮬레이션(실제 Gazebo Fortress 6.18.0 + Nav2 + SLAM Toolbox + Action)을 통해 직접 검증된 LIMO 자동 맵핑 및 이어 맵핑 패키지입니다.

- 검증 기준 패키지: `notebook/2026_11_04/01_자동맵핑/LIMO_COPY/capstone_ws/src/`
- 주요 수정 내역:
  1. `frontier.py`: 시작 셀 인플레이션 탈출 시 치명적 벽(100) 및 미탐색(-1)을 넘지 않는 8방향 연결 BFS 안전 탐색 구현 (`RobotInInflationError`), 잔여 소규모 경계 fallback(`subthreshold_groups`) 지원.
  2. `explorer.py`: 제자리 성공(변위 미달) 시 실패 카운트 증가 제외 및 15초 쿨다운 적용, 쿨다운 파라미터(`cooldown_sec`) 정상 적용, "영구 차단" 대신 3회 재시도 한도 정책(`retry_limit_reached`) 적용, 다중 경계 연속 공백 확인 후 안전 종료.
  3. `resume.py`: 레이저 스캔 불일치 카운트(`mismatch_count`)를 단순 루프 반복이 아닌 신규 스캔 타임스탬프(`scan_stamp > last_mismatch_scan_stamp`) 기준으로 누적하여 조기 강제 재초기화 방지.

| 보관본 파일 | LIMO 실차 경로 |
|---|---|
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/UPSTREAM_LICENSE` | `~/capstone_ws/src/limo_auto_mapping/UPSTREAM_LICENSE` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/config/explore.yaml` | `~/capstone_ws/src/limo_auto_mapping/config/explore.yaml` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/config/relocalization.yaml` | `~/capstone_ws/src/limo_auto_mapping/config/relocalization.yaml` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/launch/auto_mapping.launch.py` | `~/capstone_ws/src/limo_auto_mapping/launch/auto_mapping.launch.py` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/launch/auto_resume.launch.py` | `~/capstone_ws/src/limo_auto_mapping/launch/auto_resume.launch.py` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/__init__.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/__init__.py` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/explorer.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/explorer.py` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/frontier.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/frontier.py` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/localization.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/localization.py` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/policy.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/policy.py` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/resume.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/resume.py` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/server.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/server.py` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/package.xml` | `~/capstone_ws/src/limo_auto_mapping/package.xml` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/resource/limo_auto_mapping` | `~/capstone_ws/src/limo_auto_mapping/resource/limo_auto_mapping` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/setup.cfg` | `~/capstone_ws/src/limo_auto_mapping/setup.cfg` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_auto_mapping/setup.py` | `~/capstone_ws/src/limo_auto_mapping/setup.py` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_mapping_interfaces/CMakeLists.txt` | `~/capstone_ws/src/limo_mapping_interfaces/CMakeLists.txt` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_mapping_interfaces/action/AutoMapping.action` | `~/capstone_ws/src/limo_mapping_interfaces/action/AutoMapping.action` |
| `05_실제주행_장애물자동맵핑검증/LIMO_COPY/capstone_ws/src/limo_mapping_interfaces/package.xml` | `~/capstone_ws/src/limo_mapping_interfaces/package.xml` |
