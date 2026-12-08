#!/usr/bin/env bash
# 격리 ROS 2 시험: 비특권 user+net namespace(unshare -rn) 안에서 loopback만 켜고 노드와 클라이언트를 실행한다.
#  - 실제 네트워크·Tailscale·다른 ROS 그래프에 패킷이 나가지 않는다(새 netns에는 lo만 존재).
#  - ROS_DOMAIN_ID 231은 scopes.json 예약 목록에 없는 값. 공유 메모리(SHM) 전송은 호스트 /dev/shm을 쓰므로
#    같은 도메인을 쓰는 다른 프로세스가 없어야 한다(시작 전 확인).
# 검증 수준: isolated_ros2 (가상망·실차 아님).
set -eo pipefail
cd "$(dirname "$0")/.."
if [ "${1:-}" != "--inner" ]; then
  if pgrep -af "ROS_DOMAIN_ID=231" >/dev/null 2>&1; then echo "domain 231 in use?"; fi
  exec unshare -rn "$0" --inner
fi
ip link set lo up
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
LOG=$(mktemp -d)
# ros2 run(파이썬 래퍼)은 비대화형에서 SIGINT를 자식에게 전달하지 않아 종료가 멈췄다 → 실행 파일을 직접 띄운다.
./install/limo_dist_edge/lib/limo_dist_edge/edge_command_gate --ros-args -p output_topic:=/fleet/nav_cmd_vel > "$LOG/node.log" 2>&1 &
NODE=$!
cleanup() {
  kill -INT "$NODE" 2>/dev/null || true
  for _ in $(seq 1 30); do kill -0 "$NODE" 2>/dev/null || break; sleep 0.1; done
  kill -KILL "$NODE" 2>/dev/null || true
  echo "--- node log ---"; cat "$LOG/node.log"; rm -rf "$LOG"
}
trap cleanup EXIT
sleep 1.5
set +e
python3 -u tools/isolated_client.py
RC=$?
exit $RC
