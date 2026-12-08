#!/usr/bin/env bash
# [Central rosbag] 격리 namespace(전용 netns·/dev/shm, Domain 223)에서 모의 발행자를 띄우고 central_record.sh를 시험한다. 실차·Central 그래프 아님.
# 사용: test_central_record.sh <새 실행 폴더(/tmp 밖)>
# 확인: ① 필수 토픽이 모두 있으면 RECORD_OK ② 하나(압축 Depth)가 없으면 RECORD_INCOMPLETE(종료값 4) ③ 같은 폴더 재사용 거부.
set -u
V6="$(cd "$(dirname "$0")/../.." && pwd)"; RUN="$(realpath -m "${1:?새 실행 폴더}")"; [ ! -e "$RUN" ] || { echo "이미 있음" >&2; exit 3; }; mkdir -p "$RUN"
cat > "$RUN/pubs.py" <<'PY'
import sys, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
skip = sys.argv[1]
topics = ['/d3/edge/scan', '/d3/edge/odom_nav2', '/d3/edge/tf', '/d3/edge/tf_static', '/d3/edge/depth/ldc', '/d3/edge/depth/camera_info',
          '/scan', '/tf', '/tf_static', '/map', '/d3/central/state', '/d5/edge/state', '/d5/gate/status']
rclpy.init(); n = Node('fake_central')
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
pubs = [n.create_publisher(String, t, latched if t in ('/map', '/tf_static', '/d3/edge/tf_static') else 10) for t in topics if t != skip]
n.create_timer(0.1, lambda: [p.publish(String(data='x')) for p in pubs])
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
PY
one() {   # one <이름> <빼는 토픽> <기대 마지막 판정> <기대 종료값>
  local d="$RUN/$1"; mkdir -p "$d"
  unshare -rnm --fork bash -c '
    mount -t tmpfs -o size=256m tmpfs /dev/shm && ip link set lo up || exit 9
    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=223 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$1/candidate/central/fastdds_shm_local.xml" ROS_LOG_DIR="$2/ros_log" PYTHONDONTWRITEBYTECODE=1
    exec python3 -s -B "$3" "$4"' x "$V6" "$d" "$RUN/pubs.py" "$2" > "$d/pubs.log" 2>&1 &
  local u=$!; read -r -t 4 <> <(:) || true
  local g; g=$(pgrep -P "$u" -f pubs.py | head -1); [ -n "$g" ] || g=$u
  echo "central_graph:$g" > "$d/pids.txt"
  bash "$V6/integ/field/central_record.sh" "$d" "$V6" "$d/rec" --seconds 12 > "$d/record.out" 2>&1; local rc=$?
  bash "$V6/integ/field/central_record.sh" "$d" "$V6" "$d/rec" --seconds 2 > "$d/reuse.out" 2>&1; local rc2=$?
  kill -INT "$g" 2>/dev/null; kill "$u" 2>/dev/null; wait "$u" 2>/dev/null
  local verdict; verdict=$(grep -oE '^RECORD_(OK|INCOMPLETE)' "$d/record.out" | tail -1)
  if [ "$verdict" = "$3" ] && [ "$rc" = "$4" ] && [ "$rc2" = 3 ]; then echo "PASS $1 $verdict rc=$rc reuse_rc=$rc2"; else echo "FAIL $1 verdict=$verdict rc=$rc reuse_rc=$rc2"; fi
}
one complete none RECORD_OK 0
one no_depth /d3/edge/depth/ldc RECORD_INCOMPLETE 4
grep -h "^count\|^duration\|^RECORD" "$RUN"/*/record.out | head -40
