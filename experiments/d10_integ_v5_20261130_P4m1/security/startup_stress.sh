#!/usr/bin/env bash
# 보안 링크 구성의 기동 반복 시험(SECWD a08 '무응답' 재현·원인 확인). 사용: startup_stress.sh <새 run_id> <반복 수>
# 매 반복: Edge 참가자(Edge Gate·중계·Watchdog·Safety Gate·코덱)와 central_net을 **동시에** 새로 띄우고, central_net이 'stage=ready'에
# 이르는 시간을 잰다. D5_STALL_DUMP_S(15) 안에 못 이르면 gdb로 모든 스레드의 네이티브 스택을 남긴다. 두 netns·veth(MTU 1280, 멀티캐스트 끔).
# Edge 쪽 참가자도 준비 여부(ROS 그래프 상 heartbeat 발행)를 함께 본다. 키 저장소는 /tmp 0700, 종료 시 삭제.
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; EXP="$(cd "$HERE/.." && pwd)"; REPO="$(cd "$EXP/../.." && pwd)"
if [ "${D5_CLEAN_ENV:-0}" != 1 ]; then exec "$EXP/tools/clean_env.sh" bash "$HERE/$(basename "$0")" "$@"; fi
if [ "${1:-}" != "--inner" ]; then
  OUT="$EXP/runs/${1:?run_id}"; N="${2:?count}"; [ ! -e "$OUT" ] || { echo "run 폴더 존재" >&2; exit 3; }; mkdir -p "$OUT"
  . "$EXP/tools/guarded.sh"; set +e; guarded_run "$OUT" "${D5_RUN_LIMIT_S:-900}" -rn "$HERE/$(basename "$0")" --inner "$OUT" "$N"; RC=$?
  L=0; for e in /proc/[0-9]*/environ; do { tr '\0' '\n' < "$e"; } 2>/dev/null | grep -qx "D5_RUN=$1" && L=1; done; echo "LEAK_CHECK=$L rc=$RC" | tee -a "$OUT/runner.log"; exit $RC
fi
OUT="$2"; N="$3"; export D5_RUN="$(basename "$OUT")" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
DIST="$REPO/../Capstone1_limo_distributed_20261126/capstone_ws/install/dist"
GATE="$DIST/limo_dist_edge/lib/limo_dist_edge/edge_command_gate"; CODEC="$EXP/build_edge/install/limo_depth_codec/lib/limo_depth_codec/depth_codec"
WD_SITE="$DIST/limo_robot_agent/lib/python3.10/site-packages"; SAFETY_PY="$REPO/experiments/safety_chain_fix_20261113/candidate_gate_r12/nodes/stall_detector_node.py"
SEC="$(mktemp -d /tmp/d5sec-XXXXXX)"; chmod 700 "$SEC"; NETC=""; PIDS=(); STRESS=()
cleanup() { set +e; for p in "${PIDS[@]}" "${STRESS[@]}"; do kill -KILL $p 2>/dev/null; done; [ -n "$NETC" ] && kill -KILL $NETC 2>/dev/null; rm -rf "$SEC"; }
trap cleanup EXIT
set +u; source /opt/ros/humble/setup.bash; source "$DIST/setup.bash"; set -u
ip link set lo up; unshare -n sleep 3000 & NETC=$!; sleep 0.3
ip link add veth_e type veth peer name veth_c; ip link set veth_c netns $NETC; ip addr add 10.77.0.1/24 dev veth_e; ip link set veth_e mtu 1280 multicast off up
nsenter -t $NETC -n --preserve-credentials sh -c "ip link set lo up; ip addr add 10.77.0.2/24 dev veth_c; ip link set veth_c mtu 1280 multicast off up"
export ROS_DOMAIN_ID=220 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOG_DIR="$OUT/ros"
LINK_UNLIMITED=/mock_cam/depth/image_raw,/camera/depth/points python3 -I "$HERE/static_peer_xml.py" "$OUT/link.xml" 1200 0 10.77.0.1 10.77.0.2 > /dev/null
export FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/link.xml"
python3 -I "$HERE/make_policy.py" link "$OUT/policy.xml" > /dev/null
ros2 security create_keystore "$SEC/ks" > /dev/null; ros2 security generate_artifacts -k "$SEC/ks" -p "$OUT/policy.xml" > /dev/null
python3 -I "$HERE/sign_governance.py" "$SEC/ks" SIGN ENCRYPT ENCRYPT "$OUT/governance.xml" 'rt/camera/depth/*' > /dev/null
S() { [ "${D5_NOSEC:-0}" = 1 ] && return 0; echo "ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE=$SEC/ks ROS_SECURITY_ENCLAVE_OVERRIDE=/d5/$1"; }
echo "iter,name,phase,exit" > "$OUT/exits.csv"
# 부하 루프는 스스로 기한(900 s)을 가진다. timeout 래퍼를 KILL하면 자식이 고아로 남았다(s06: 24개가 약 2시간 잔류).
for k in $(seq 1 "${D5_STRESS_LOOPS:-0}"); do [ "${D5_STRESS_LOOPS:-0}" != 0 ] && { python3 -I -c 'import time
end = time.monotonic() + 900
while time.monotonic() < end: pass' > /dev/null 2>&1 & STRESS+=($!); }; done
: > "$OUT/iterations.csv"; echo "iter,central_ready_s,central_exit,edge_hb_seen,dumped" >> "$OUT/iterations.csv"
for i in $(seq 1 "$N"); do
  I="$OUT/i$i"; mkdir -p "$I"; PIDS=()
  env $(S edge_gate) PYTHONFAULTHANDLER=1 "$GATE" --ros-args --params-file "$EXP/tests/vnet/edge_gate_d5.yaml" > "$I/gate.log" 2>&1 & PIDS+=($!)
  env $(S relay) PYTHONFAULTHANDLER=1 python3 -s -u "$EXP/candidate/edge_link/edge_watchdog_relay.py" > "$I/relay.log" 2>&1 & PIDS+=($!)
  env $(S watchdog) PYTHONFAULTHANDLER=1 PYTHONPATH="$WD_SITE:$PYTHONPATH" python3 -s -u -m limo_robot_agent.motion_watchdog > "$I/wd.log" 2>&1 & PIDS+=($!)
  env $(S safety_gate) PYTHONFAULTHANDLER=1 python3 -s -u "$SAFETY_PY" --ros-args -r __node:=stall_detector_node -r /cmd_vel:=/cmd_vel_locked > "$I/safety.log" 2>&1 & PIDS+=($!)
  env $(S codec) "$CODEC" --ros-args -p mode:=compress -p codec:=zstd3 -r camera/depth/image_raw:=/mock_cam/depth/image_raw \
    -r camera/depth/camera_info:=/mock_cam/depth/camera_info -r depth/ldc:=/camera/depth/ldc -r depth/camera_info:=/camera/depth/camera_info \
    -r status_json:=/mock/codec_status > "$I/codec.log" 2>&1 & PIDS+=($!)
  T0=$(date +%s.%N)
  nsenter -t $NETC -n --preserve-credentials env $(S central_net) D5_STARTUP_TIMEOUT_S="${D5_STARTUP_TIMEOUT_S:-25}" python3 -s -u -X faulthandler "$EXP/candidate/edge_link/central_net.py" \
    --ipc "$SEC/nosock" --issuer-id 77 --assume-synced --supervision > "$I/net.log" 2>&1 & NET=$!; PIDS+=($NET)
  READY=; DUMP=0
  while :; do
    if grep -q "stage=ready" "$I/net.log"; then READY=$(python3 -I -c "print('%.2f'%($(date +%s.%N)-$T0))"); break; fi
    kill -0 $NET 2>/dev/null || break
    el=$(python3 -I -c "print(int($(date +%s.%N)-$T0))")
    if [ "$el" -ge "${D5_STALL_DUMP_S:-15}" ] && [ $DUMP = 0 ]; then
      DUMP=1; timeout 40 gdb -p $NET -batch -ex "set pagination off" -ex "thread apply all bt" > "$I/gdb_central_net.txt" 2>&1 || true; fi
    sleep 0.1
  done
  # Edge Gate heartbeat가 Central 쪽에서 보이는지(발견·핸드셰이크 성립의 증거). 준비된 경우에만 본다.
  HB=-; if [ -n "$READY" ]; then HB=$(nsenter -t $NETC -n --preserve-credentials env $(S central_net) timeout 8 python3 -s "$HERE/hb_probe.py" 2>/dev/null | tail -1); fi
  EX=running; if ! kill -0 $NET 2>/dev/null; then set +e; wait $NET; EX=$?; set -e; fi
  echo "$i,${READY:--},$EX,$HB,$DUMP" >> "$OUT/iterations.csv"
  # 충돌 시점 구분: (1) 정지 신호를 보내기 전에 이미 죽었는가(기동·실행 중) (2) SIGINT 뒤 종료 코드(정리 중 충돌). 139=SIGSEGV, 134=SIGABRT.
  sleep "${D5_RUN_S:-1.0}"
  names=(gate relay wd safety codec net); i2=0
  for p in "${PIDS[@]}"; do if ! kill -0 $p 2>/dev/null; then set +e; wait $p; c=$?; set -e; echo "$i,${names[$i2]},before_stop,$c" >> "$OUT/exits.csv"; fi; i2=$((i2+1)); done
  for p in "${PIDS[@]}"; do kill -INT $p 2>/dev/null || true; done
  for k in $(seq 1 60); do alive=0; for p in "${PIDS[@]}"; do kill -0 $p 2>/dev/null && alive=1; done; [ $alive = 0 ] && break; sleep 0.1; done
  i2=0; for p in "${PIDS[@]}"; do if kill -0 $p 2>/dev/null; then kill -KILL $p 2>/dev/null; echo "$i,${names[$i2]},killed_after_6s,-" >> "$OUT/exits.csv"; wait $p 2>/dev/null || true
      elif ! grep -q "^$i,${names[$i2]},before_stop" "$OUT/exits.csv"; then set +e; wait $p; c=$?; set -e; echo "$i,${names[$i2]},after_int,$c" >> "$OUT/exits.csv"; fi; i2=$((i2+1)); done
  rm -rf "$I/ros" 2>/dev/null || true
  # 충돌이 없고 준비된 반복의 로그만 지운다(실패·충돌 로그는 보존).
  if [ -n "$READY" ] && [ $DUMP = 0 ] && [ "${D5_KEEP_ALL:-0}" != 1 ] && ! grep -qE "^$i,[a-z]+,(before_stop,|after_int,1[3-9][0-9])" "$OUT/exits.csv"; then rm -f "$I"/{gate,relay,wd,safety,codec}.log; fi
done
python3 -I - "$OUT/iterations.csv" <<'PY' | tee -a "$OUT/runner.log"
import csv, sys
r = list(csv.DictReader(open(sys.argv[1])))
t = sorted(float(x['central_ready_s']) for x in r if x['central_ready_s'] != '-')
import collections
ex = [x for x in csv.DictReader(open(sys.argv[1].replace('iterations', 'exits'))) if x['phase'] == 'before_stop' or x['exit'] not in ('0', '-', '130', '2')]
print('abnormal exits', collections.Counter((x['name'], x['phase'], x['exit']) for x in ex))
print('iterations', len(r), 'ready', len(t), 'not_ready', len(r) - len(t), 'ready_s p50/max', t and (t[len(t)//2], t[-1]),
      'hb_missing', sum(x['edge_hb_seen'] == 'NO' for x in r), 'dumps', sum(x['dumped'] == '1' for x in r))
PY
