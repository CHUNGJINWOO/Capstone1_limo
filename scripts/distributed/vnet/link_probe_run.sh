#!/usr/bin/env bash
# Rust R2 limo_link 격리 가상망 시험 1회: Edge netns(시험용 Edge 모의) ↔ veth ↔ Central netns(세션 클라이언트).
# 실차·실제 네트워크·ROS 미사용. 시험용 Edge 모의는 모터에 연결되지 않는다(실차 안전 계층 대체 아님).
# 사용: link_probe_run.sh "<netem|none>" <초> <단절 초(0=없음)> <출력 폴더>
#   단절은 시작 후 8 s에 Edge veth를 내렸다 올린다. 벽시각은 link_events.txt에 남긴다(같은 호스트 시계 → 사건 순서 비교 가능).
set -eo pipefail
if [ "${1:-}" != "--inner" ]; then exec unshare -rn "$0" --inner "$@"; fi
shift
NETEM="$1"; DUR="$2"; OUTAGE="$3"; OUT="$4"
HERE="$(cd "$(dirname "$0")" && pwd)"
BIN="$HERE/../../../rust/target/release/limo_link_probe"
[ -x "$BIN" ] || { echo "build first: cargo build --release -p limo_link"; exit 2; }
mkdir -p "$OUT"
ip link set lo up
unshare -n sleep $((DUR + 20)) & C=$!; sleep 0.3
ip link add veth_e type veth peer name veth_c
ip link set veth_c netns $C
ip addr add 10.77.0.1/24 dev veth_e; ip link set veth_e up
CN() { nsenter -t $C -n --preserve-credentials "$@"; }
CN sh -c "ip link set lo up; ip addr add 10.77.0.2/24 dev veth_c; ip link set veth_c up"
if [ "$NETEM" != "none" ]; then
  tc qdisc add dev veth_e root netem $NETEM
  CN tc qdisc add dev veth_c root netem $NETEM
fi
"$BIN" edge --listen tcp/10.77.0.1:7450 --secs $((DUR + 2)) --out "$OUT/edge.json" > "$OUT/edge.log" 2>&1 &
E=$!
sleep 0.5
CN "$BIN" central --connect tcp/10.77.0.1:7450 --secs "$DUR" --out "$OUT/central.json" > "$OUT/central.log" 2>&1 &
CP=$!
: > "$OUT/link_events.txt"
if [ "$OUTAGE" != "0" ]; then
  (sleep 8; echo "down $(date +%s.%N)" >> "$OUT/link_events.txt"; ip link set veth_e down; sleep "$OUTAGE";
   ip link set veth_e up; echo "up $(date +%s.%N)" >> "$OUT/link_events.txt") &
fi
wait $CP || echo "central exit $?"
wait $E || echo "edge exit $?"
kill $C 2>/dev/null || true
echo done
