# Fleet Terminal 경합 — T5a1

기존 run5 FAIL 원본 보존. Agent가 `nav2_action_result` 메타를 fsync한 뒤 `self.active=None`으로 GoalHandle 소유 표현을 지우고, 최종 ACK의 상태 저장은 그 뒤에 수행했다. 그 사이 상태 snapshot이 서버에 도착하면 recovery.py의 `check_execution()`이 기존 EXECUTING 명령에 대응하는 Handle이 없다며 재조정한다. 실제 run5 DB에는 같은 명령 `c_9e554604c60f`/UUID `93ad15c1ccbe4c55829dc0e925be5406`에 대해 EXECUTING→RECONCILIATION_REQUIRED 후 약 5ms 뒤 SUCCEEDED가 기록됐다. Gate supervisor AUTHORITY_LOST 래치는 이후 사건이다. 상대 이벤트 로그의 monotonic 시계와 DB wall clock을 직접 뺄셈하지 않았다.

수정: Agent는 최종 ACK/terminal status의 저널 영속 성공 전 GoalHandle 소유 표현을 지우지 않는다. 저장 실패 시 소유와 재조정 상태를 유지한다. Server는 active가 없는 상태를 검사할 때 같은 robot·command·mission·Agent boot·Nav2 result 출처·Server가 이전에 관찰한 UUID·명령 Safety Context가 전부 일치하는 유일한 terminal 저널만 먼저 처리한다. 증거 누락·불일치·중복·old boot는 기존 RECONCILIATION_REQUIRED 유지. Gate와 외부 FollowPath 운영 차단 코드는 변경하지 않았다. 실제 Agent 인증·외부 Goal 출처 증명은 범위 밖이다.

실패 전 재현 `before_clean.log`: 26개 중 1 FAIL. 최종 `after_expanded.log`: 상속된 기준선 포함 36/36 PASS. Agent 순서 및 저널 실패 `agent_order.log` 2/2 PASS; Agent 17/17, Server 안전 24/24, r8 47/47, DB 3/3, HTTP+ROS stub E2E 16/16 PASS. 최초 제한 샌드박스의 loopback 16 ERROR는 `e2e.log`에 보존했으며 실제 loopback 허용 `e2e_loopback.log`에서 재실행했다. 테스트는 단독 격리 환경이며 실차나 실제 Gate Attestation은 아니다.

SIM_ONLY 실제 Gazebo `repeat01`: Gate NORMAL, Fleet 임무 2개와 실제 Nav2 terminal 모두 SUCCEEDED, 두 임무 사이 신규 임무 승인, 종료 3초 후 Gate NORMAL 및 두 임무의 재조정 이벤트 없음. checks 7 PASS, 0 FAIL. Goal UUID는 `d9ce68567ea54cbbad4ff460e451884d`, `118a9f7aae89468bae03b9e1f477f264`; rosbag·GT·Journal·Gate·DB는 `repeat01/office_r8_fleet_agent_kill/`. 이번 단일 실행으로 반복 재현성 전체를 확정하지 않는다.

웹 `terminal_web01`은 Nav2 미기동·센서 미수신 및 Fast DDS 공유 메모리 초기화 오류가 관측돼 Gate INITIALIZING, UI POST 409, 후속 실행 SKIP이다. 로그는 기존 `experiments/fleet_sim_function_20261117_F6b4/terminal_web01/`과 이 폴더의 `terminal_web01.console`. `web02`는 유휴 증거 누락으로 Gate가 latch되어 UI 409였고 수정 이후 웹 성공 재현은 미완료다. 새 낙하 방지 요청에 따라 추가 Fleet 주행·LiDAR/SIGKILL 재시험을 시작하지 않았다. 직전 run5 FAIL과 기존 gateway·보안 FAIL은 그대로 유지한다.

재현: `experiments/terminal_race_20261117_T5a1/run_isolated.sh NEW_ID 217 repeat_office.py`; 테스트는 `PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s fleet_control/tests -p 'test_terminal*.py'`. Gate·UI·실차 코드는 손대지 않았으며 공통 문서 변경은 이 문서 링크 제안으로 보류한다. 정상 이후 재조정의 미해결 FAIL은 반복·웹 재검증이 끝날 때까지 유지한다.
