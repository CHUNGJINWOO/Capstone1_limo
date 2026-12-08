#!/usr/bin/env bash
# 격리 ROS 2 시험: 비특권 user+net namespace(unshare -rn) 안에서 loopback만 켜고 노드+장애 주입 클라이언트 실행.
# 새 netns에는 lo만 있으므로 실제 Wi-Fi·Tailscale·다른 ROS 그래프로 패킷이 나가지 않는다.
# 주의: Fast DDS 공유 메모리(SHM) 전송은 호스트 /dev/shm을 쓰므로 같은 ROS_DOMAIN_ID(231)를 쓰는 다른 프로세스가 없어야 한다.
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then exec unshare -rn "$0" --inner; fi
source "$(dirname "$0")/common.sh"
ip link set lo up
source "$WS/install/dist/setup.bash"
export ROS_DOMAIN_ID=231 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
LOG=$(mktemp -d)
# ros2 run 래퍼는 비대화형에서 SIGINT를 자식에 전달하지 않아 종료가 멈췄다 → 실행 파일 직접 실행
"$WS/install/dist/limo_dist_edge/lib/limo_dist_edge/edge_command_gate" --ros-args \
  -p required_input_topics:="['/test/required_input']" -p required_input_types:="['std_msgs/msg/String']" \
  -p approval_issuers:="[77]" > "$LOG/node.log" 2>&1 &   # 77 = 시험 클라이언트의 승인 출처 라벨
NODE=$!
export GATE_PID=$NODE   # 클라이언트가 마지막에 SIGKILL 시험에 사용
cleanup() {
  kill -INT "$NODE" 2>/dev/null || true
  for _ in $(seq 1 30); do kill -0 "$NODE" 2>/dev/null || break; sleep 0.1; done
  kill -KILL "$NODE" 2>/dev/null || true
  echo "--- node log ---"; cat "$LOG/node.log"; rm -rf "$LOG"
}
trap cleanup EXIT
sleep 1.5
set +e
python3 -u "$WS/src/limo_dist_edge/scripts/isolated_client.py"
exit $?
