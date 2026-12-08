#!/usr/bin/env bash
# 격리 시험(2D 모의): 정지 확인 도구가 실제 Nav2 경로(smoother→collision monitor→light_safety)를 지나 동작하는지, 잠금 출력 dry-run.
# 사용: wheel_chain.sh <새 실행 이름>
set -eo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$HERE/../.." && pwd)"; RUN="$HERE/runs/03_$1"
[ ! -e "$RUN" ] || { echo "이미 있음: $RUN" >&2; exit 2; }; mkdir -p "$RUN/roslog"
source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"
export ROS_DOMAIN_ID=41 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$RUN/roslog" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml"
sha256sum "$HERE"/launch/*.py "$HERE"/config/*.yaml "$HERE"/safety/*.py "$HERE/deploy/wheel_stop_check.py" > "$RUN/inputs.sha256"
# pid 이름공간: 이 sh가 끝나면 안의 모든 프로세스가 함께 끝난다(남아서 공용 잠금을 잡는 일을 막는다)
exec flock -w ${SMOKE_LOCK_WAIT:-300} /tmp/d5_vnet.lock unshare -rnpf --mount-proc --kill-child sh -c '
  ip link set lo up && ip link set lo multicast on || exit 9
  H=$1; R=$2
  setsid env --default-signal=INT,TERM python3 -s -u "$H/tests/mock_world.py" "$R" > "$R/world.log" 2>&1 & W=$!
  setsid env --default-signal=INT,TERM ros2 launch "$H/launch/light_mapping.launch.py" start_sensors:=false camera:=true icp:=true > "$R/stack.log" 2>&1 & S=$!
  python3 -s -B - <<PY
import json, time, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node("chain_wait"); st = {}
n.create_subscription(String, "/safety/status", lambda m: st.update(json.loads(m.data)), 10)
end = time.monotonic() + 60
while time.monotonic() < end and st.get("state") != "NORMAL":
    rclpy.spin_once(n, timeout_sec=0.2)
print("safety", st.get("state"), st.get("reasons")); n.destroy_node(); rclpy.try_shutdown()
PY
  sleep 8
  rc=0
  for ev in ${CHAIN_EVENTS:-authority_false authority_silent}; do
    WHEEL_CHECK_LOCKED_DRY_RUN=1 timeout 60 python3 -s -B "$H/deploy/wheel_stop_check.py" $ev "$R/$ev.json" 2>&1 | tee "$R/$ev.log" || rc=1
  done
  /bin/kill -INT -- -$S -$W 2>/dev/null; timeout 15 tail --pid=$S -f /dev/null; exit $rc
' sh "$HERE" "$RUN"
