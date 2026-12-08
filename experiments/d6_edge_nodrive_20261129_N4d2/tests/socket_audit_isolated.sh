#!/usr/bin/env bash
# [D6 2026-11-30] dds_socket_audit.py·link_probe.py 격리 확인. 두 netns(ts·lan). Edge netns에서 발행자를 plain/restricted XML로 띄우고
# 그 netns 안에서 감사기를 돌린다. 기대(미리 정함): plain → VIOLATION(0.0.0.0 또는 LAN 주소), restricted → DDS_SOCKETS_OK. link_probe는 tailscale 없이 ICMP만 측정.
set -u
OUT="${1:?}"; C="${2:?}"; HERE="$(cd "$(dirname "$0")/.." && pwd)"
[ "${D5_ISOLATED:-}" = 1 ] || exit 2; [ ! -e "$OUT" ] || exit 3; mkdir -p "$OUT"; R="$OUT/result.txt"; : > "$R"; F=0
unshare -n sleep 200 & E=$!; sleep 0.3
ip link add ts_c type veth peer name ts_e netns "$E"; ip link add lan_c type veth peer name lan_e netns "$E"
ip addr add 10.88.0.2/24 dev ts_c; ip addr add 10.77.0.2/24 dev lan_c; ip link set ts_c up; ip link set lan_c up
nsenter -t "$E" -n sh -c 'ip link set lo up; ip addr add 10.88.0.1/24 dev ts_e; ip addr add 10.77.0.1/24 dev lan_e; ip link set ts_e up; ip link set lan_e up'
sleep 2; set +u; source /opt/ros/humble/setup.bash; set -u
python3 -I "$C/security/static_peer_xml.py" "$OUT/plain.xml" 1200 0 10.88.0.1 10.88.0.2 > /dev/null
python3 -I "$HERE/tools/peer_xml_restrict.py" "$OUT/plain.xml" "$OUT/restricted.xml" 10.88.0.1,127.0.0.1 > /dev/null
for cond in plain restricted; do
  nsenter -t "$E" -n env ROS_DOMAIN_ID=224 ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/$cond.xml" timeout 12 python3 -s -B "$HERE/tests/fake_scan_pub.py" > "$OUT/$cond.pub.log" 2>&1 & P=$!
  sleep 5; nsenter -t "$E" -n python3 -I "$HERE/tools/dds_socket_audit.py" --allow 10.88.0.1,127.0.0.1 --out "$OUT/$cond.audit.json" > "$OUT/$cond.audit.txt" 2>&1
  v="$(tail -1 "$OUT/$cond.audit.txt")"; echo "INFO $cond $v" | tee -a "$R"; echo "INFO $cond sockets $(head -1 "$OUT/$cond.audit.txt" | cut -c1-200)" >> "$R"
  case "$cond:$v" in plain:*VIOLATION*|restricted:*DDS_SOCKETS_OK*) echo "PASS audit_$cond" | tee -a "$R";; *) echo "FAIL audit_$cond" | tee -a "$R"; F=1;; esac
  wait "$P" 2>/dev/null
done
python3 -I "$HERE/tools/link_probe.py" --peer 10.88.0.1 --dur 8 --interval 2 --out "$OUT/probe" > "$OUT/probe.log" 2>&1
python3 -c "import json;s=json.load(open('$OUT/probe/summary.json'));i=s['icmp'];print('INFO probe icmp sent',i['sent'],'recv',i['received'],'loss',i['loss_ratio'],'p50',i['rtt_ms']['p50'],'jitter',i['jitter_ms'],'tsping_ok',s['tsping']['ok'],'peer_found',s['peer_found_samples'])" | tee -a "$R"
# [a2] tailscale CLI는 netns 안에서도 호스트 tailscaled 소켓에 닿는다 → 10.88.0.1은 tailnet 피어가 아니므로 '찾지 못함'으로 기록돼야 한다(성공으로 바꾸지 않음)
python3 -c "import json,sys;s=json.load(open('$OUT/probe/summary.json'));sys.exit(0 if (s['peer_found_samples']==0 and s['tsping']['ok']==0 and s['direct_ratio'] is None and s['icmp']['received']>0) else 1)" \
  && echo "PASS probe_not_tailnet_peer_recorded_as_not_found" | tee -a "$R" || { echo "FAIL probe_tailscale_state" | tee -a "$R"; F=1; }
kill -KILL "$E"; wait "$E" 2>/dev/null
echo "RESULT $([ $F = 0 ] && echo SOCKET_AUDIT_PASS || echo SOCKET_AUDIT_FAIL)" | tee -a "$R"; exit $F
