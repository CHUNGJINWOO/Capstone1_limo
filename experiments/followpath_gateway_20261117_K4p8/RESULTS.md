# SIM_ONLY FollowPath Action Gateway — K4p8

## 범위

독립 `gateway.py`는 실제 ROS 2 Humble rclpy `nav2_msgs/action/FollowPath` ActionServer `/gateway_follow_path`와 ActionClient `/controller_follow_path`를 연결한다. Controller는 독립 프로세스의 **모의 ActionServer**다. ActionServer가 제출자의 신뢰 가능한 프로세스 정체성을 제공한다고 가정하지 않는다. 본 파일은 운영 Nav2/Agent/Server/Gate에 연결되지 않으며 보안 Gateway가 아니다.

Gateway는 상위 accepted GoalHandle UUID와 별도로 uuid4 하위 UUID를 만든다. `MAY_HAVE_SENT` 상위·하위 쌍을 JSON 임시 파일 fsync, rename, 디렉터리 fsync 후 `send_goal_async(goal_uuid=...)`로 보낸다. 하위 response UUID를 비교하고 acceptance를 기록한다. feedback, terminal result 및 상위 취소에 대한 하위 개별 handle 취소를 중계한다. 상위 ActionServer의 수락은 하위 Controller 수락과 별개다. 재시작 시 terminal이 아닌 journal 상태가 하나라도 있거나 journal 손상 시 새로운 Goal을 차단한다. 부하 시험·전원 차단 디스크 내구성·Nav2 상태 복구는 미검증이다.

프로토타입의 실제 결함: 하위 서버 미응답/전송 결과 불명 또는 저장 오류에서 상위 Action을 ABORTED로 끝내지만 하위 Goal이 실행 중일 가능성이 있다. journal은 차단 상태를 유지하나, 상위 ABORTED는 하위 terminal 증거가 아니다. 정상 중계·실험용 코드로만 사용하며 운영에 사용하지 않는다. 상위 cancel ACK 역시 하위 terminal이 아니다.

## 실제 격리 ROS 시험 (`run03/run.log`)

user/net/mount namespace, lo만, /dev/shm tmpfs, ROS_DOMAIN_ID=222, ROS_SECURITY_ENABLE=false. Controller·Gateway는 별도 프로세스, 테스트 client는 독립 노드. 실제 rclpy 송수신이다.

- 상위 UUID `464fb89d481a4fe49a54cfd1046b3563`, 하위 UUID `9f4e3af735e74241a4d27d5ff504075a`: 수락·저널 연결·feedback PASS.
- 활성 Goal 동안 다른 Goal 수락 거부 PASS. 같은 UUID 재전송/idempotency는 미시험.
- 상위 UUID 개별 cancel → 하위 Goal 취소 → 상위 Terminal CANCELED(5), journal CANCELED PASS.
- 별도 untrusted 노드가 Gateway Goal을 실제 수락받음: 제출자 인증 **FAIL**.
- 별도 서비스 cancel-all이 Gateway에 수용되어 활성 하위 Goal 취소: 취소 전달 관찰 PASS, cancel-all 권한 제한 **FAIL**.
- `/controller_follow_path` 직접 클라이언트 Goal 수락: 직접 우회 차단 **FAIL**.
- 활성 Goal 수락 후 Gateway 프로세스 SIGKILL; 같은 journal을 새 프로세스가 읽고 미확정 상태 보존·새 Goal 거절 PASS. 이전 하위 Goal의 실제 재조회·종료 증거 획득은 미구현. SIGKILL 시 Gate 독립 정지 미시험.
- 서로 다른 journal의 중복 Gateway, 동일 인증정보 복제, 위조·증거 재사용, 실제 SROS2 결합은 이 run에서는 SKIP. 동일 인증정보 복제는 기존 `experiments/nav2_action_boundary_20261117_C6n1/`에서 FAIL로 유지.

실행 결과의 `direct_bypass_reproduced` 및 `untrusted_bypass_reproduced`는 **취약점 재현에 성공했다는 뜻**이고 보안 판정은 FAIL이다. `run01`, `run02`, `run03` 각각 별도 journal 및 프로세스 로그 보존. `run03/controller0.log`에 Controller 실제 하위 UUID가 기록된다. rosbag은 실행하지 않았다.

## 재현

`run03`을 덮어쓰지 않도록 새 시험 폴더로 gateway.py/test_ros.py를 복사한 뒤 출력 경로와 journal 경로를 새 경로로 설정한다.

```bash
unshare --user --map-root-user --net --mount bash -c '
 mount -t tmpfs -o size=64m tmpfs /dev/shm
 ip link set lo up
 source /opt/ros/humble/setup.bash
 export CAPSTONE_PRIVATE_ROS_TEST=1 ROS_DOMAIN_ID=222 ROS_LOCALHOST_ONLY=1 ROS_SECURITY_ENABLE=false PYTHONDONTWRITEBYTECODE=1
 export GW_OUTPUT="$PWD/<새_시험_폴더>" GW_JOURNAL="$PWD/<새_시험_폴더>/journal.json"
 python3 <새_시험_폴더>/test_ros.py
'
```

기존 Nav2 BT Action 이름 remap 및 Controller 연결은 구조적으로 가능해 보이지만 실제 통합·권한 정책·작동 검증은 하지 않았다. 미인가 직접 Goal/cancel-all 차단, 동일 credential 복제와 중복 Gateway fencing, gate 독립 차단, 불확실 결과의 terminal 처리, 재시작 후 목표 재조정이 선행조건이다. Agent의 NAV2_FOREIGN_GOAL_ACTIVE는 그대로다. 실제 Nav2·Gazebo·실차, Fault·SIGKILL E2E, rosbag·GT는 SKIP. 공통 문서는 충돌 회피를 위해 직접 수정하지 않는다. commit/push/PR 없음.
