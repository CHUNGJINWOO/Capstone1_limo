#!/usr/bin/env bash
# [D6 2026-11-30 Claude-03] 인터페이스 제한(peer_xml_restrict.py locators 모드)이 **같은 장치 안의 ROS 2 통신**에 주는 영향 격리 시험.
# 구성: iface_restrict_isolated.sh와 같은 두 netns(ts 10.88.0.0/24 'Tailscale', lan 10.77.0.0/24). Edge netns 안에 발행자 1 + 로컬 구독자 1,
#   Central에 구독자 1. 시나리오(D6_SCEN):
#   steady  : 20 s 정상
#   addr_loss: 6 s 뒤 Edge의 Tailscale 주소를 6 s 동안 지웠다가 다시 붙인다(tailscaled 재시작·주소 상실 흉내)
#   cold_start: Edge Tailscale 주소가 **없는 상태**에서 Edge 쪽을 시작하고 8 s 뒤 주소를 붙인다
# 측정: 구독자별 1초 단위 수신 수(타임라인), 판정은 하지 않고 기록만 한다(설계 판단 근거용). 실제 tailscale0와 커널 동작은 다를 수 있다.
# 사용(격리): flock ... unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && D5_ISOLATED=1 D6_SCEN=<시나리오> <이 스크립트> <기록 폴더> <C5r2>"
set -u
OUT="${1:?}"; C="${2:?}"; SCEN="${D6_SCEN:-steady}"; MODE="${D6_RESTRICT_MODE:-locators}"; HERE="$(cd "$(dirname "$0")/.." && pwd)"
[ "${D5_ISOLATED:-}" = 1 ] || { echo '격리 이름공간에서만' >&2; exit 2; }
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }
mkdir -p "$OUT"; R="$OUT/result.txt"; echo "INFO scen=$SCEN mode=$MODE extra_addr=${D6_EXTRA_ADDR:-none}" > "$R"
unshare -n sleep 300 & E=$!; sleep 0.3
ip link add ts_c type veth peer name ts_e netns "$E" && ip link add lan_c type veth peer name lan_e netns "$E" || exit 4
for i in ts_c lan_c; do sysctl -q -w net.ipv6.conf.$i.disable_ipv6=1 || exit 7; done
nsenter -t "$E" -n sh -c 'for i in ts_e lan_e; do sysctl -q -w net.ipv6.conf.$i.disable_ipv6=1 || exit 7; done; ip link set lo up; ip addr add 10.77.0.1/24 dev lan_e; ip link set ts_e up; ip link set lan_e up' || exit 5
ip addr add 10.88.0.2/24 dev ts_c; ip addr add 10.77.0.2/24 dev lan_c; ip link set ts_c up; ip link set lan_c up
[ "$SCEN" = cold_start ] || nsenter -t "$E" -n ip addr add 10.88.0.1/24 dev ts_e
sleep 2
set +u; source /opt/ros/humble/setup.bash; set -u
python3 -I "$C/security/static_peer_xml.py" "$OUT/plain.xml" 1200 0 10.88.0.1 10.88.0.2 > /dev/null || exit 6
python3 -I "$HERE/tools/peer_xml_restrict.py" "$OUT/plain.xml" "$OUT/edge.xml" "10.88.0.1${D6_EXTRA_ADDR:-}" "$MODE" > /dev/null || exit 6
python3 -I "$HERE/tools/peer_xml_restrict.py" "$OUT/plain.xml" "$OUT/central.xml" "10.88.0.2${D6_EXTRA_ADDR:-}" "$MODE" > /dev/null || exit 6
cat > "$OUT/timeline_sub.py" <<'EOF'
import sys, time, rclpy
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node(sys.argv[2]); t0 = time.time(); bins = {}
n.create_subscription(LaserScan, '/scan', lambda m: bins.__setitem__(int(time.time() - t0), bins.get(int(time.time() - t0), 0) + 1), 10)
while time.time() - t0 < float(sys.argv[1]): rclpy.spin_once(n, timeout_sec=0.05)
print('timeline', ' '.join(str(bins.get(i, 0)) for i in range(int(float(sys.argv[1])))), 'total', sum(bins.values()), flush=True)
n.destroy_node(); rclpy.try_shutdown()
EOF
cat > "$OUT/pub.py" <<'EOF'
import time, rclpy
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('d6_q_pub'); p = n.create_publisher(LaserScan, '/scan', 10); end = time.time() + 26
while time.time() < end:
    m = LaserScan(); m.header.frame_id = 'laser_link'; m.ranges = [1.0] * 244; p.publish(m); time.sleep(0.05)
n.destroy_node(); rclpy.try_shutdown()
EOF
ED=(nsenter -t "$E" -n env ROS_DOMAIN_ID=223 ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/edge.xml")
"${ED[@]}" python3 -s -B "$OUT/pub.py" > "$OUT/pub.log" 2>&1 & P=$!
"${ED[@]}" python3 -s -B "$OUT/timeline_sub.py" 24 d6_q_local > "$OUT/local_sub.log" 2>&1 & L=$!
env ROS_DOMAIN_ID=223 ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/central.xml" python3 -s -B "$OUT/timeline_sub.py" 24 d6_q_central > "$OUT/central_sub.log" 2>&1 & CS=$!
case "$SCEN" in
  addr_loss) sleep 6; nsenter -t "$E" -n ip addr del 10.88.0.1/24 dev ts_e; echo "EVENT t=6 addr_removed" >> "$R"; sleep 6; nsenter -t "$E" -n ip addr add 10.88.0.1/24 dev ts_e; echo "EVENT t=12 addr_restored" >> "$R";;
  cold_start) sleep 8; nsenter -t "$E" -n ip addr add 10.88.0.1/24 dev ts_e; echo "EVENT t=8 addr_added" >> "$R";;
esac
wait "$L" "$CS" "$P" 2>/dev/null
echo "LOCAL   $(grep timeline "$OUT/local_sub.log")" | tee -a "$R"
echo "CENTRAL $(grep timeline "$OUT/central_sub.log")" | tee -a "$R"
grep -hiE "error|exception|Traceback" "$OUT"/pub.log "$OUT"/local_sub.log "$OUT"/central_sub.log | head -5 | sed 's/^/INFO log: /' | tee -a "$R"
kill -KILL "$E" 2>/dev/null; wait "$E" 2>/dev/null
echo "RESULT RECORDED scen=$SCEN" | tee -a "$R"
