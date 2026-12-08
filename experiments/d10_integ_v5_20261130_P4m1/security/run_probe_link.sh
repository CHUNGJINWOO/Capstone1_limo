#!/usr/bin/env bash
# 보안 + 정적 피어를 '두 호스트' 가상 링크(veth, MTU 1280, 멀티캐스트 꺼짐 — Tailscale 모사)에서 시험하고 패킷 크기를 잰다.
# 사용: run_probe_link.sh <새 run_id>. 발행은 netns B(10.78.0.2, Edge 역할), 수신은 A(10.78.0.1). 키는 /tmp 0700 임시 폴더, 종료 시 삭제.
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; EXP="$(cd "$HERE/.." && pwd)"; REPO="$(cd "$EXP/../.." && pwd)"
if [ "${D5_CLEAN_ENV:-0}" != 1 ]; then exec "$EXP/tools/clean_env.sh" bash "$HERE/$(basename "$0")" "$@"; fi
if [ "${1:-}" != "--inner" ]; then
  OUT="$EXP/runs/${1:?run_id}"; [ ! -e "$OUT" ] || { echo "run 폴더 존재" >&2; exit 3; }; mkdir -p "$OUT"
  set +e; unshare -rn "$0" --inner "$OUT"; exit $?
fi
OUT="$2"; export D5_RUN="$(basename "$OUT")"
SEC="$(mktemp -d /tmp/d5sec-XXXXXX)"; chmod 700 "$SEC"; PIDS=(); NETC=""
cleanup() { set +e; for p in "${PIDS[@]}"; do kill -KILL $p 2>/dev/null; done; [ -n "$NETC" ] && kill -KILL $NETC 2>/dev/null; rm -rf "$SEC"; }
trap cleanup EXIT
set +u; source /opt/ros/humble/setup.bash; set -u
ip link set lo up; unshare -n sleep 600 & NETC=$!; sleep 0.3
ip link add veth_a type veth peer name veth_b; ip link set veth_b netns $NETC
ip addr add 10.78.0.1/24 dev veth_a; ip link set veth_a mtu 1280 multicast off up
CN() { nsenter -t $NETC -n --preserve-credentials "$@"; }
CN sh -c "ip link set lo up; ip addr add 10.78.0.2/24 dev veth_b; ip link set veth_b mtu 1280 multicast off up"
export ROS_DOMAIN_ID=220 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$OUT/ros"
python3 -I "$HERE/make_policy.py" probe "$OUT/policy_probe.xml"
ros2 security create_keystore "$SEC/ks" > /dev/null
ros2 security generate_artifacts -k "$SEC/ks" -p "$OUT/policy_probe.xml" > /dev/null
one() { local name="$1" secure="$2" wmax="$3" tmax="$4" size="$5"
  python3 -I "$HERE/static_peer_xml.py" "$OUT/$name.xml" "$wmax" "$tmax" 10.78.0.1 10.78.0.2 > /dev/null
  local se=() pe=()
  if [ "$secure" = 1 ]; then
    local c=(ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE="$SEC/ks")
    se=("${c[@]}" ROS_SECURITY_ENCLAVE_OVERRIDE=/probe/sub); pe=("${c[@]}" ROS_SECURITY_ENCLAVE_OVERRIDE=/probe/pub); fi
  python3 -s -B "$REPO/experiments/d1_depth_codec_20261127_C7d2/scripts/pcap_lite.py" veth_a "$SEC/$name.pcap" > /dev/null 2>&1 & local cap=$!; PIDS+=($cap); sleep 0.5
  env "${se[@]}" FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/$name.xml" PROBE_BYTES=$size timeout 30 python3 -s "$HERE/probe.py" sub 12 "$OUT/$name.sub.json" > "$OUT/$name.sub.log" 2>&1 & local s=$!
  CN env "${pe[@]}" FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/$name.xml" PROBE_BYTES=$size timeout 30 python3 -s "$HERE/probe.py" pub 10 "$OUT/$name.pub.json" > "$OUT/$name.pub.log" 2>&1 & local p=$!
  wait $s || true; wait $p || true; kill -INT $cap 2>/dev/null; wait $cap 2>/dev/null || true
  python3 -s -B "$EXP/tests/vnet/pcap_summary.py" "$SEC/$name.pcap" > "$OUT/$name.pcap.json"
  python3 -I "$HERE/pcap_hist.py" "$SEC/$name.pcap" > "$OUT/$name.hist.json"
  python3 -I "$HERE/pcap_layers.py" "$SEC/$name.pcap" 10.78.0.2 > "$OUT/$name.layers.json"
  echo "$name layers $(cat "$OUT/$name.layers.json")" >> "$OUT/layers.txt"
  python3 -I -c 'import json,sys
r=lambda p: json.load(open(p))
a,b,c=r(sys.argv[2]),r(sys.argv[3]),r(sys.argv[4]); print("%-30s sent=%s received=%s max_udp=%s ip_fragments=%s edge_mbit=%s"%(sys.argv[1],a["sent"],b["received"],c["max_udp_payload"],c["ip_fragments"],(c["by_source"].get("10.78.0.2") or {}).get("mean_mbit_s")))' \
    "$name" "$OUT/$name.pub.json" "$OUT/$name.sub.json" "$OUT/$name.pcap.json" | tee -a "$OUT/summary.txt"; }
if [ "${D5_PROBE_VARIANT:-base}" = layers ]; then
  # 어느 설정이 어느 트래픽(발견·핸드셰이크 / 사용자 데이터)을 분할하는가. 보안 실행은 후보 governance(rtps SIGN)를 쓴다.
  python3 -I "$HERE/sign_governance.py" "$SEC/ks" SIGN ENCRYPT ENCRYPT "$OUT/governance.xml" >> "$OUT/gov.log"
  for sec in 0 1; do t=$([ $sec = 1 ] && echo secure || echo plain)
    #   이름                     보안  writer 전송  표본
    one ${t}_none              $sec  0      0     50000
    one ${t}_writer1200        $sec  1200   0     50000
    LINK_PARTICIPANT_MAX=1200 one ${t}_participant1200 $sec 0 0 50000
    one ${t}_transport1200     $sec  0      1200  50000
    one ${t}_transport4000     $sec  0      4000  50000
    LINK_UNLIMITED=/probe/topic one ${t}_writer1200_topic_exempt $sec 1200 0 50000
    one ${t}_writer1200_small  $sec  1200   0     100
  done
  exit 0
fi
if [ "${D5_PROBE_VARIANT:-base}" = edge ]; then
  # MTU 경계 크기의 표본(BestEffort, 센서와 같은 QoS)이 writer 한도별로 IP 조각이 되는지 본다. 후보 governance 사용.
  python3 -I "$HERE/sign_governance.py" "$SEC/ks" SIGN ENCRYPT ENCRYPT "$OUT/governance.xml" >> "$OUT/gov.log"
  export PROBE_BE=1
  for w in 1200 1100 1000; do for n in 800 1050 1100 1150 1500 2000; do
    one secure_w${w}_be${n} 1 $w 0 $n
  done; done
  for n in 1100 2000; do one plain_w1200_be${n} 0 1200 0 $n; done
  exit 0
fi
if [ "${D5_PROBE_VARIANT:-base}" = relbe ]; then
  # p04의 BestEffort 결과가 신뢰성 QoS 때문인지, 데이터 보호 때문인지 가른다(보호 해제는 원인 분리용 대조군이며 후보 설정이 아니다).
  for g in ENCRYPT NONE; do
    python3 -I "$HERE/sign_governance.py" "$SEC/ks" SIGN $([ $g = NONE ] && echo NONE NONE || echo ENCRYPT ENCRYPT) "$OUT/governance_$g.xml" >> "$OUT/gov.log"
    for be in 0 1; do for n in 1100 2000; do PROBE_BE=$be one prot${g}_be${be}_w1200_$n 1 1200 0 $n; done; done
  done
  exit 0
fi
if [ "${D5_PROBE_VARIANT:-base}" = hb ]; then
  one secure_w1200_50k_hb100     1 1200 0 50000
  LINK_HB=default one secure_w1200_50k_hbdef 1 1200 0 50000
  LINK_HB=default one plain_w1200_50k_hbdef  0 1200 0 50000
  one secure_w1100_50k_hb100     1 1100 0 50000
  LINK_HB=default one secure_nolimit_50k_hbdef 1 0 0 50000
  exit 0
fi
if [ "${D5_PROBE_VARIANT:-base}" = hist ]; then
  one plain_w1200_50k      0 1200 0 50000
  one secure_w1200_50k     1 1200 0 50000
  one secure_w4000_50k     1 4000 0 50000
  exit 0
fi
if [ "${D5_PROBE_VARIANT:-base}" = gov ]; then
  gv() { local name="$1" r="$2" m="$3" d="$4" w="$5"
    python3 -I "$HERE/sign_governance.py" "$SEC/ks" "$r" "$m" "$d" "$OUT/$name.governance.xml" >> "$OUT/gov.log"
    one "$name" 1 "$w" 0 50000; }
  ls "$SEC/ks/enclaves" > /dev/null
  gv g_rtpsNONE_metaSIGN_dataENC_w1200  NONE SIGN ENCRYPT 1200
  gv g_rtpsSIGN_metaNONE_dataNONE_w1200 SIGN NONE NONE    1200
  gv g_rtpsNONE_metaNONE_dataNONE_w1200 NONE NONE NONE    1200
  gv g_rtpsNONE_metaSIGN_dataNONE_w1200 NONE SIGN NONE    1200
  gv g_rtpsSIGN_metaENC_dataENC_w1252   SIGN ENCRYPT ENCRYPT 1252
  exit 0
fi
#   이름                      보안 writer 전송   표본
one plain_w1200_100           0    1200   0     100
one plain_w1200_50k           0    1200   0     50000
one secure_nolimit_50k        1    0      0     50000
one secure_w1200_100          1    1200   0     100
one secure_w1200_50k          1    1200   0     50000
one secure_w1200_t8000_50k    1    1200   8000  50000
one secure_t1200_50k          1    0      1200  50000
