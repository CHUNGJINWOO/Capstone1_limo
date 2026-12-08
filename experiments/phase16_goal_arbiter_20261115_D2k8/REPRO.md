# 재현 명령 (새 결과 경로 사용)

기존 실험 로그를 덮어쓰지 않는다. 아래 Action 시험에는 user/network/mount namespace와 tmpfs mount 권한이 필요하다. 격리 실패 시 중단한다.

```bash
unshare --user --map-root-user --net --mount bash -c '
  set -e
  mount -t tmpfs -o size=64m tmpfs /dev/shm
  ip link set lo up
  source /opt/ros/humble/setup.bash
  export CAPSTONE_PRIVATE_ROS_TEST=1 ROS_DOMAIN_ID=222 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp ROS_SECURITY_ENABLE=false
  python3 experiments/phase16_goal_arbiter_20261115_D2k8/test_action.py
'
```

SROS2 시험은 새 `/tmp` 전용 0700 폴더 아래 `ros2 security create_keystore`, `create_enclave`(`/server`, `/agent`, `/web`, `/rmf`, `/explore`, `/second`)와 각각의 `create_permission <keystore> /<role> <policy.xml>`로 생성한다. 동일한 namespace 생성 후 domain 0, `ROS_LOCALHOST_ONLY=1`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_SECURITY_ENABLE=true`, `ROS_SECURITY_STRATEGY=Enforce`, `ROS_SECURITY_KEYSTORE=<새 keystore>`를 사용한다. `experiments/phase15_sros2_20261115_F8v2/probe.py server`와 `agent`를 독립 프로세스로 시작한 상태에서 `access_probe.py web`, `rmf`, `explore`, `second`를 각각 실행한다. 테스트 키를 운영에 사용하거나 저장소에 추가하지 않는다.
