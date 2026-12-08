#!/usr/bin/env bash
# [D6 2026-11-30 Claude-03] 정적 피어 XML 인터페이스 제한 효과 격리 시험. 실제 망·Tailscale을 쓰지 않는다.
# 구성: 바깥 이름공간 = Central, 자식 netns = Edge. 두 링크(veth)를 잇는다: ts(10.88.0.0/24, 'Tailscale' 역할), lan(10.77.0.0/24, '무선 LAN' 역할).
# 조건 plain(static_peer_xml.py 출력 그대로) / restricted(peer_xml_restrict.py 적용)에서 Edge가 /scan을 발행하고 Central이 받는다.
# 측정: Central 쪽 lan_c·ts_c 수신 바이트·패킷(전후 차이), Central 수신 메시지 수. 판정 기준(미리 정함):
#   restricted: Central 수신 > 0 이고 lan 수신 패킷 = 0 → PASS.  plain: 관측값만 기록(LAN 사용 여부의 근거).
# 사용(격리 안에서): flock ... unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && D5_ISOLATED=1 <이 스크립트> <기록 폴더> <실행 사본(C5r2)>"
set -u
OUT="${1:?}"; C="${2:?}"; HERE="$(cd "$(dirname "$0")/.." && pwd)"
[ "${D5_ISOLATED:-}" = 1 ] || { echo '격리 이름공간에서만' >&2; exit 2; }
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }
mkdir -p "$OUT"; R="$OUT/result.txt"; : > "$R"
unshare -n sleep 600 & E=$!; sleep 0.3
ip link add ts_c type veth peer name ts_e netns "$E" && ip link add lan_c type veth peer name lan_e netns "$E" || exit 4
# [p3] IPv6를 시험 링크에서 끈다: p2에서 restricted의 LAN 수신 1패킷(70 B)은 링크가 올라올 때의 IPv6 라우터 요청 크기와 같았다(추정).
#      DDS는 IPv4만 쓰므로 IPv6를 끄는 것은 판정 기준(LAN 수신 0)을 바꾸지 않고 혼입 요인만 없앤다. 끄지 못하면 시험을 시작하지 않는다.
for i in ts_c lan_c; do sysctl -q -w net.ipv6.conf.$i.disable_ipv6=1 || exit 7; done
nsenter -t "$E" -n sh -c 'for i in ts_e lan_e; do sysctl -q -w net.ipv6.conf.$i.disable_ipv6=1 || exit 7; done' || exit 7
ip addr add 10.88.0.2/24 dev ts_c; ip addr add 10.77.0.2/24 dev lan_c; ip link set ts_c up; ip link set lan_c up
nsenter -t "$E" -n sh -c 'ip link set lo up; ip addr add 10.88.0.1/24 dev ts_e; ip addr add 10.77.0.1/24 dev lan_e; ip link set ts_e up; ip link set lan_e up' || exit 5
sleep 2   # 링크 안정 대기(두 조건 모두 같은 조건에서 시작)
echo "INFO order=${D6_ORDER:-plain restricted}" >> "$R"
set +u; source /opt/ros/humble/setup.bash; set -u
SUB="$OUT/count_sub.py"
cat > "$SUB" <<'EOF'
import sys, time, rclpy
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('d6_count_sub'); c = [0]
n.create_subscription(LaserScan, '/scan', lambda m: c.__setitem__(0, c[0] + 1), 10)
end = time.time() + float(sys.argv[1])
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
print('received', c[0]); n.destroy_node(); rclpy.try_shutdown()
EOF
# [p2] /sys는 새 netns에서 다시 마운트하지 않으면 호스트 인터페이스를 보인다(p1 계수 무효). /proc/net/dev는 읽는 프로세스의 netns 값이다.
ctr() { sed 's/:/ /' /proc/net/dev | awk -v i="$1" -v k="$2" '$1==i { print (k=="bytes") ? $2 : $3 }'; }   # 'ts_c:123'처럼 붙는 경우 대비
pass() { echo "PASS $*" | tee -a "$R"; }; fail() { echo "FAIL $*" | tee -a "$R"; F=1; }; F=0
# plain XML은 restricted의 입력이므로 순서와 관계없이 먼저 만든다
python3 -I "$C/security/static_peer_xml.py" "$OUT/plain.edge.xml" 1200 0 10.88.0.1 10.88.0.2 > /dev/null && cp "$OUT/plain.edge.xml" "$OUT/plain.central.xml" || exit 6
for cond in ${D6_ORDER:-plain restricted}; do
  if [ "$cond" = restricted ]; then   # 제한본은 plain 원본에서 새 파일로 만든다(이동·덮어쓰기 없음)
    # [p6] D6_RESTRICT_MODE=whitelist|locators (기본 whitelist)
    python3 -I "$HERE/tools/peer_xml_restrict.py" "$OUT/plain.edge.xml" "$OUT/restricted.edge.xml" "10.88.0.1${D6_EXTRA_ADDR:-}" "${D6_RESTRICT_MODE:-whitelist}" > /dev/null || exit 6
    python3 -I "$HERE/tools/peer_xml_restrict.py" "$OUT/plain.edge.xml" "$OUT/restricted.central.xml" "10.88.0.2${D6_EXTRA_ADDR:-}" "${D6_RESTRICT_MODE:-whitelist}" > /dev/null || exit 6
    echo "INFO restrict_mode=${D6_RESTRICT_MODE:-whitelist} extra_addr=${D6_EXTRA_ADDR:-none}" >> "$R"
  fi
  dom=$([ "$cond" = plain ] && echo 221 || echo 222)
  l0p=$(ctr lan_c packets); l0b=$(ctr lan_c bytes); t0b=$(ctr ts_c bytes)
  nsenter -t "$E" -n env ROS_DOMAIN_ID=$dom ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/$cond.edge.xml" \
    timeout 14 python3 -s -B "$HERE/tests/fake_scan_pub.py" > "$OUT/$cond.pub.log" 2>&1 & P=$!
  # [p5] Central 쪽 참가자 둘(c6: 한 호스트 다중 참가자에서 발견 실패). 둘 다 받아야 한다.
  env ROS_DOMAIN_ID=$dom ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/$cond.central.xml" python3 -s -B "$SUB" 12 > "$OUT/$cond.sub2.log" 2>&1 & S2=$!
  env ROS_DOMAIN_ID=$dom ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/$cond.central.xml" python3 -s -B "$SUB" 12 > "$OUT/$cond.sub.log" 2>&1
  wait "$S2" 2>/dev/null; wait "$P" 2>/dev/null
  got2="$(grep -oE 'received [0-9]+' "$OUT/$cond.sub2.log" | awk '{print $2}')"; echo "INFO $cond second_subscriber_received=${got2:-0}" | tee -a "$R"
  [ "$cond" = restricted ] && { [ "${got2:-0}" -gt 0 ] && pass "restricted_second_participant_receives(received=$got2)" || fail restricted_second_participant_no_data; }
  lp=$(( $(ctr lan_c packets) - l0p )); lb=$(( $(ctr lan_c bytes) - l0b )); tb=$(( $(ctr ts_c bytes) - t0b ))
  got="$(grep -oE 'received [0-9]+' "$OUT/$cond.sub.log" | awk '{print $2}')"
  echo "INFO $cond received=${got:-0} lan_rx_packets=$lp lan_rx_bytes=$lb ts_rx_bytes=$tb" | tee -a "$R"
  if [ "$cond" = restricted ]; then
    [ "${got:-0}" -gt 0 ] && pass "restricted_data_flows(received=$got)" || fail "restricted_no_data"
    [ "$lp" = 0 ] && pass "restricted_lan_silent" || fail "restricted_lan_rx_packets=$lp"
  fi
done
kill -KILL "$E" 2>/dev/null; wait "$E" 2>/dev/null   # [p2] p1은 인자 없는 wait가 남은 자식을 기다리며 멈췄다
echo "RESULT $([ $F = 0 ] && echo IFACE_RESTRICT_PASS || echo IFACE_RESTRICT_FAIL)" | tee -a "$R"
exit $F
