# 시험 계측 수정 상세

## 수정 범위

원본 `experiments/failure_limits_verification/`와 `notebook/2026_11_05/04_저속_진단_목표기록/`는 보존했다. 새 시험 도구는 `experiments/failure_measurement_audit_20261105/`에 만들었다. 운영 패키지의 `server.py`, `explorer.py`, `frontier.py`, launch, YAML은 이번 작업에서 바꾸지 않았다.

| 새 시험 파일 | 수정한 부분 | 이유 |
|---|---|---|
| `models/limo_instrumented.sdf` | 차체·네 바퀴의 기존 collision마다 접촉 센서 추가, 위치 관측 plugin 추가 | 지도 좌표가 장애물 사각형에 들어갔다는 이유로 접촉을 추정하지 않고 물리 엔진의 접촉을 받기 위해 |
| `worlds/world_scenario_*.sdf` | 원본 A~D에 Contact system만 추가 | 시험 환경 형상을 바꾸지 않고 접촉 센서를 작동시키기 위해 |
| `worlds/calibration.sdf` | 별도 교정 벽 추가 | 알려진 위치의 벽에 닿았을 때 위치 계측과 접촉 계측이 실제로 작동하는지 확인하기 위해 |
| `scripts/run_audit.py` `check_provenance()` | package prefix·실제 import 경로·17개 원본 파일 해시 확인 | 의도한 자동 맵핑 코드가 실행되는지 보장하기 위해 |
| 같은 파일 `validate_instrumentation()` | 관측용 추가분을 제외한 모델 XML 비교 | 시험을 쉽게 만들려고 차체 형상이나 주행 물리를 바꾸지 않았는지 확인하기 위해 |
| 같은 파일 `OwnedProcesses.pose_stream()` | Gazebo 원본 Pose_V의 바깥 header timestamp를 보존해 월드 pose 수집 | Pose_V를 TFMessage로 bridge했을 때 stamp가 0으로 전달돼 위치 표본이 하나로 합쳐진 문제를 해결하기 위해 |
| 같은 파일 `on_contacts()` | scoped collision 이름·entity ID·깊이·timestamp 보존, 바닥 접촉과 장애물 접촉 구분 | 반복 메시지 수를 충돌 횟수로 잘못 부르는 문제를 제거하기 위해 |
| 같은 파일 `parameters()` | `ParameterType.PARAMETER_DOUBLE_ARRAY` 상수 사용 | double array를 잘못 읽어 smoother 속도 배열이 비어 보이는 문제를 해결하기 위해 |
| 같은 파일 `blocker_on_plan()` | 실제 이동 확인 → 최신 경로의 현재 위치 이후 점 선택 → map/world 정합 → 기존 장애물 없는 영역 확인 | 로봇과 겹치거나 이미 지나간 위치에 박스를 놓는 문제를 막기 위해 |
| 같은 파일 D 조건 판정 | 생성 응답·실제 박스 월드 위치·생성 전 비용·생성 후 박스 영역 비용을 따로 기록 | 서비스 성공만으로 차단 조건이 만들어졌다고 가정하지 않기 위해 |
| 같은 파일 D 영역 정합·`on_grid()` | 현재 map TF와 현재 월드 pose로 영역 재정합, 원시 global costmap과 TF 값 보존 | SLAM의 좌표 보정을 반영하고 관측 실패를 이후 재검토할 수 있게 하기 위해 |
| 같은 파일 종료 처리 | Action 취소 수락과 최종 Result를 별도로 기다림, 자신이 시작한 프로세스 그룹만 정리 | 취소 요청만 보낸 뒤 응답 누락을 놓치거나 다른 작업을 종료하지 않기 위해 |
| `scripts/audit_metrics.py` | costmap 원점 yaw와 floor 반영, timestamp·접촉쌍 중복 제거, 실제 월드 이동 거리 산출, 박스 표면 영역 비용 검사 | 좌표계 혼용·중복 계측·박스 중심만 검사하는 오류를 제거하기 위해 |
| `scripts/test_audit_metrics.py` | 위 계산의 경계·회전·중복·표면 표시 검사 6개 | 시험 판정 계산을 독립적으로 확인하기 위해 |
| `scripts/summarize_results.py` | 원시 결과를 수정하지 않고 별도 관측 요약 생성 | 사실 관측과 해석을 분리하고 이전 실행 기록을 보존하기 위해 |

## 판정 표현 변경

- 예전 `contacts` 사각형 포함 표본 수 → 실제 Gazebo 비바닥 접촉 표본 수와 접촉쌍별 연속 구간. 연속 구간도 독립적인 충격 횟수로 단정하지 않는다.
- cmd_vel이 있는데 map 위치가 그대로임 → 바퀴 헛돎으로 확정하지 않는다. 이번 시험의 wheel slip은 모두 `not_measured`다.
- 같은 목표를 두 번 보냄 → 무한 루프로 확정하지 않는다. 재시도 한도와 최종 Action Result까지 관측한다.
- 박스 생성 성공 → 경로 차단 성공으로 확정하지 않는다. 실제 위치와 비용 변화를 별도로 확인한다.
- 박스 중심 비용 0 → 미감지로 확정하지 않는다. 레이저가 반사되는 표면에만 장애물 셀이 생길 수 있어 영역 검사로 보완했다.
- 기동 실패 → 해당 주행 조건 통과로 처리하지 않는다.
- `ABORTED` → 그 자체만으로 실패 방어의 결함이라고 하지 않는다. 밀집 시작 차단, 부분 지도 저장, 통신 실패를 각각 구분한다.

## 이번 수정이 해결하지 않은 항목

실물 유리 인식, 책상 보강대 인식, 차체 높이를 포함한 3차원 통과 가능성, 후방 목표의 조향 가능성, 실제 충돌 후 health lost의 원인은 이번 작업에서 해결하거나 검증하지 않았다. 이 문서는 시험 계측 교정 기록이다.
