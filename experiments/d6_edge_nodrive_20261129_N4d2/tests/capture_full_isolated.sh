#!/usr/bin/env bash
# [D6 2026-11-30 Claude-03] 무구동 수집 경로 통합 격리 시험(노트북 한 대, 실차·실제 링크 없음).
#   Edge(배포 묶음의 무구동 launch, 보안 없는 정적 피어) + 실제 LIMO 기록의 /scan 재생 + Central central_capture.sh(link|full)
#   을 하나의 격리 네트워크 이름공간(가짜 tailscale0: Central 10.88.0.2, Edge 10.88.0.1)에서 함께 돌린다.
# 확인하려는 것: (1) Edge·Central이 같은 정적 피어 설정으로 붙어 링크 원본이 기록된다 (2) full 모드에서 시계가 없을 때(격리 이름공간에는
#   chronyd가 없다) central_net이 동기를 가정하지 않고, 그래도 링크 원본 기록은 계속된다 (3) 구동 토픽 끝점 0 (4) 정리 후 잔류 프로세스 0.
# 확인하지 못하는 것: 실제 Tailscale 지연·손실, 실제 센서, 시계가 맞은 상태의 full(SLAM 입력 허용), LIMO 자원.
# 반드시 격리 이름공간 안에서 실행(D5_ISOLATED=1):
#   flock /tmp/d5-testbench-$(id -u).lock unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && D5_ISOLATED=1 <이 스크립트> <기록 폴더> <묶음 폴더> <C4r1 실행 사본> <재생할 bag> <link|full> <초>"
set -u
OUT="${1:?}"; B="${2:?}"; C4="${3:?}"; BAG="${4:?}"; MODE="${5:?}"; DUR="${6:?}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"; REPO="$(cd "$C4/../.." && pwd)"
[ "${D5_ISOLATED:-}" = 1 ] || { echo '격리 이름공간에서만' >&2; exit 2; }
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }
mkdir -p "$OUT/edge_run"; R="$OUT/result.txt"; : > "$R"
# [c8] D6_TWONS=1: 현장에 가까운 두 호스트 배치. Edge는 자식 netns, 링크 둘(veth): tailscale0↔ts_e(10.88.0.0/24), lan_c↔lan_e(10.77.0.0/24, '무선 LAN').
#      Central 쪽 이름을 tailscale0으로 두어 central_capture.sh가 그대로 주소를 찾는다. IPv6는 끈다(p3와 같은 이유). LAN 수신 계수를 기록한다.
EX=()
if [ "${D6_TWONS:-0}" = 1 ]; then
  unshare -n sleep 900 & ENS=$!; sleep 0.3
  ip link add tailscale0 type veth peer name ts_e netns "$ENS" && ip link add lan_c type veth peer name lan_e netns "$ENS" || exit 4
  for i in tailscale0 lan_c; do sysctl -q -w net.ipv6.conf.$i.disable_ipv6=1 || exit 4; done
  ip addr add 10.88.0.2/24 dev tailscale0; ip addr add 10.77.0.2/24 dev lan_c; ip link set tailscale0 up; ip link set lan_c up
  nsenter -t "$ENS" -n sh -c 'for i in ts_e lan_e; do sysctl -q -w net.ipv6.conf.$i.disable_ipv6=1 || exit 4; done; ip link set lo up; ip addr add 10.88.0.1/24 dev ts_e; ip addr add 10.77.0.1/24 dev lan_e; ip link set ts_e up; ip link set lan_e up' || exit 4
  EX=(nsenter -t "$ENS" -n); sleep 2
  lan0="$(sed 's/:/ /' /proc/net/dev | awk '$1=="lan_c"{print $3}')"
else
  ip link add tailscale0 type dummy && ip addr add 10.88.0.2/24 dev tailscale0 && ip addr add 10.88.0.1/24 dev tailscale0 && ip link set tailscale0 up || exit 4
fi
echo "INFO twons=${D6_TWONS:-0}" > "$OUT/topology.txt"
KEY=/tmp/d6key/limo-01.hmac; (umask 077; mkdir -p /tmp/d6key; head -c 48 /dev/urandom > "$KEY")      # 시험 키: tmpfs, 값은 출력하지 않는다
set +u; source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"; source "$B/install_close/local_setup.bash"; set -u
XML="$OUT/edge_static_peers.xml"
env LINK_UNLIMITED=/camera/depth/image_raw,/camera/depth/points python3 -I "$C4/security/static_peer_xml.py" "$OUT/edge_static_peers.base.xml" 1200 0 10.88.0.1 10.88.0.2 > "$OUT/xml.log" 2>&1 || exit 5
# [c6] Edge도 현장 절차와 같이 자기 주소(10.88.0.1)로 제한한다(묶음의 nodrive/tools/peer_xml_restrict.py)
python3 -I "$B/nodrive/tools/peer_xml_restrict.py" "$OUT/edge_static_peers.base.xml" "$XML" 10.88.0.1,127.0.0.1 >> "$OUT/xml.log" 2>&1 || exit 5
# Edge 쪽 환경 = tools/edge_env.example.sh의 '보안 없는 정적 피어' 대안(무구동 수집 전용)
EDGE_ENV=(ROS_DOMAIN_ID=220 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$XML")
setsid "${EX[@]}" env "${EDGE_ENV[@]}" ros2 launch "$B/nodrive/launch/d5_edge_nodrive.launch.py" run_dir:="$OUT/edge_run" \
  gate_executable:="$B/install_close/limo_dist_edge/lib/limo_dist_edge/edge_command_gate" \
  codec_executable:="$B/install_codec/limo_depth_codec/lib/limo_depth_codec/depth_codec" \
  clock_reporter:="$B/py/edge_link/edge_clock_reporter.py" clock_key_file:="$KEY" use_depth:=true record:=true > "$OUT/edge_launch.log" 2>&1 & EL=$!
sleep 6
# 실제 LIMO 기록(2026-11-19)의 /scan만 재생한다. 헤더 시각은 기록 당시 값이다(지연 값은 이 시험에서 의미 없음).
setsid "${EX[@]}" env "${EDGE_ENV[@]}" ros2 bag play "$BAG" --topics /scan > "$OUT/replay.log" 2>&1 & RP=$!
# [c10] 양성 대조가 있는 끝점 검사(대조 발행자 + 실제로 떠 있는 Gate의 gate_sink가 보여야 한다). 첫 판(c1~c9)은 발견 실패를 '끝점 0'으로 셌다.
( sleep $((DUR / 2 + 8)); "${EX[@]}" env "${EDGE_ENV[@]}" timeout 40 python3 -s -B "$HERE/tools/drive_endpoint_check.py" --wait 6 --expect-publisher /d6/nodrive/gate_sink --out "$OUT/endpoints_mid.json" > "$OUT/endpoints_mid.txt" 2>&1 ) & GM=$!
"$HERE/tools/central_capture.sh" "$OUT/central" "$C4" "$MODE" "$DUR" --edge-ip 10.88.0.1 $([ "$MODE" = full ] && echo --hmac-key "$KEY") > "$OUT/central_capture.log" 2>&1; CRC=$?
wait "$GM"
kill -INT -- -"$RP" 2>/dev/null; kill -INT -- -"$EL" 2>/dev/null
for i in $(seq 1 60); do kill -0 "$EL" 2>/dev/null || break; sleep 0.25; done
kill -0 "$EL" 2>/dev/null && { echo "FORCED_STOP edge_launch" >> "$R"; kill -KILL -- -"$EL"; }
# [c8 수정] 자식 netns를 붙잡는 sleep은 SIGTERM을 무시한 채 상속될 수 있다 → 인자 없는 wait 전에 이름을 지정해 기다린다(c8에서 멈춤)
wait "$EL" "$RP" 2>/dev/null
ros2 bag info "$OUT/edge_run/edge_bag" > "$OUT/edge_bag.info.txt" 2>&1
pass() { echo "PASS $*" | tee -a "$R"; }; fail() { echo "FAIL $*" | tee -a "$R"; F=1; }; F=0
cat "$OUT/topology.txt" >> "$R"
if [ "${D6_TWONS:-0}" = 1 ]; then
  lan1="$(sed 's/:/ /' /proc/net/dev | awk '$1=="lan_c"{print $3}')"; lp=$((lan1 - lan0))
  [ "$lp" = 0 ] && pass "lan_silent_during_capture" || fail "lan_rx_packets=$lp"
  kill -KILL "$ENS" 2>/dev/null; wait "$ENS" 2>/dev/null
fi
[ "$CRC" = 0 ] && grep -q CAPTURE_DONE "$OUT/central/capture_log.txt" && pass "central_capture_done(rc=$CRC)" || fail "central_capture(rc=$CRC)"
cnt() { awk -v t="$2" '$0 ~ "Topic: "t" " {for(i=1;i<=NF;i++) if($i=="Count:") print $(i+1)}' "$1" | head -1; }
s="$(cnt "$OUT/central/link_bag.info.txt" /scan)"; [ "${s:-0}" -gt 0 ] && pass "link_bag_scan=$s" || fail "link_bag_scan=${s:-0}"
o="$(cnt "$OUT/central/link_bag.info.txt" /odom_nav2)"; echo "INFO link_bag_odom_nav2=${o:-0} heartbeat=$(cnt "$OUT/central/link_bag.info.txt" /edge/heartbeat) clock_health=$(cnt "$OUT/central/link_bag.info.txt" /edge/clock_health)" | tee -a "$R"
e="$(cnt "$OUT/edge_bag.info.txt" /scan)"; [ "${e:-0}" -gt 0 ] && pass "edge_bag_scan=$e" || fail "edge_bag_scan=${e:-0}"
ev="$(tail -1 "$OUT/endpoints_mid.txt")"; [ "$ev" = 'RESULT NO_DRIVE_ENDPOINTS' ] && pass "no_drive_endpoints_mid($(head -1 "$OUT/endpoints_mid.txt" | cut -c1-90))" || fail "drive_endpoints_mid:$ev"
(cd "$OUT/central" && sha256sum -c --quiet SHA256SUMS) && pass central_sha256sums || fail central_sha256sums
if [ "$MODE" = full ]; then
  [ -s "$OUT/central/net_status.jsonl" ] && pass "net_status_written(lines=$(wc -l < "$OUT/central/net_status.jsonl"))" || fail net_status_missing
  # 시계 없음 → 동기를 가정하지 않아야 한다: 상태에 synced=true가 한 번이라도 나오면 실패
  grep -qE '"(clock_synced|synced|sync_ok)": *true' "$OUT/central/net_status.jsonl" && fail "clock_reported_synced_without_chronyd" || pass "no_false_clock_sync"
  echo "INFO net_status_last $(tail -1 "$OUT/central/net_status.jsonl" | cut -c1-400)" >> "$R"
  c="$(cnt "$OUT/central/central_bag.info.txt" /d3/central/state)"; echo "INFO central_bag_d3_state=${c:-0} map=$(cnt "$OUT/central/central_bag.info.txt" /map) scan_slam=$(cnt "$OUT/central/central_bag.info.txt" /scan_slam)" | tee -a "$R"
fi
left="$(ps -eo pid,args | grep -E '[r]os2|[e]dge_command_gate|[d]epth_codec|[c]entral_net|[c]lock_ingest|[s]lam_toolbox' | grep -v "$0" )"
[ -z "$left" ] && pass no_residual_processes || { fail residual_processes; echo "$left" >> "$R"; }
grep -E 'process has died' "$OUT/edge_launch.log" | sed -E 's/.*\[ERROR\] \[([^]]+)\].*exit code (-?[0-9]+).*/INFO edge_died \1 rc=\2/' | tee -a "$R"
echo "RESULT $([ $F = 0 ] && echo CAPTURE_ISOLATED_PASS || echo CAPTURE_ISOLATED_FAIL) mode=$MODE" | tee -a "$R"
exit $F
