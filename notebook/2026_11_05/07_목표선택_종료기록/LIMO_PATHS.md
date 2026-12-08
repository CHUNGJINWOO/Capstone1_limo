# LIMO에 옮길 파일과 경로

기존 자동 맵핑 패키지가 있는 `~/capstone_ws` 기준이다. `LIMO_COPY/capstone_ws/` 아래 구조를 그대로 대응시킨다. 기존 파일은 먼저 별도 백업한다. setup.py·package.xml·CMakeLists.txt는 변경하지 않는다.

| 보관 파일: `LIMO_COPY/capstone_ws/src/` 아래 | LIMO 경로 | 작업 |
|---|---|---|
| `limo_auto_mapping/limo_auto_mapping/server.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/server.py` | 교체 |
| `limo_auto_mapping/limo_auto_mapping/explorer.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/explorer.py` | 교체 |
| `limo_auto_mapping/limo_auto_mapping/frontier.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/frontier.py` | 교체 |
| `limo_auto_mapping/limo_auto_mapping/selection.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/selection.py` | 추가 |
| `limo_auto_mapping/limo_auto_mapping/journal.py` | `~/capstone_ws/src/limo_auto_mapping/limo_auto_mapping/journal.py` | 추가 |
| `limo_auto_mapping/config/explore.yaml` | `~/capstone_ws/src/limo_auto_mapping/config/explore.yaml` | 교체 |
| `limo_auto_mapping/launch/auto_mapping.launch.py` | `~/capstone_ws/src/limo_auto_mapping/launch/auto_mapping.launch.py` | 이전 04번 수정분 포함·교체 |
| `limo_auto_mapping/config/nav2_mapping_slow.yaml` | `~/capstone_ws/src/limo_auto_mapping/config/nav2_mapping_slow.yaml` | 이전 04번 수정분 포함·추가 또는 교체 |
| `limo_mapping_interfaces/action/AutoMapping.action` | `~/capstone_ws/src/limo_mapping_interfaces/action/AutoMapping.action` | 교체 |

총 9개 파일. 04번 저속 launch·YAML을 이미 반영했다면 그 두 파일의 내용은 같다. 나머지 7개가 04번 대비 신규 변경분이다.

전송 제외: records, src 전체 보관본, 시험 workspace, build/install/log, COLCON_IGNORE. 이 변경분은 신규 설치용 전체 패키지 묶음이 아니다.

Action 정의가 바뀌므로 두 패키지를 함께 빌드하고, 관련 터미널의 install을 source한 뒤 서버·클라이언트를 모두 재시작한다. 실행 및 취소·기록 확인 명령은 RUN_ON_LIMO.md (공개본 미포함)에 있다.
