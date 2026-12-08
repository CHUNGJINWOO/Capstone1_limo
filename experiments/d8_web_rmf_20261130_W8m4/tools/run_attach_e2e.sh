#!/usr/bin/env bash
# [점검] 호스트 웹 서버(시험 계정) + 중계 outside + 격리 namespace의 모의 게이트 + agent_attach.sh(중계 inside + 실제 distributed_adapter).
# 실차·실제 게이트·LIMO 아님. 실제 계정 폴더를 쓰지 않는다. 토큰 값은 출력·기록하지 않는다. 사용: tools/run_attach_e2e.sh <새 이름>
set -u
NAME=${1:?}; HERE=$(cd "$(dirname "$0")/.." && pwd); EXP=$(dirname "$HERE"); V6="$EXP/d11_integ_v6_20261130_K2r7"; OUT="$HERE/logs/$NAME"; PORT=18490
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; echo "waiting for shared lock $(date +%T)"; flock -w 1800 9 || { echo "공용 시험 잠금 대기 시간 초과: 실행하지 않음" >&2; exit 75; }; echo "lock held $(date +%T)"
ss -ltn | grep -q ":$PORT " && { echo "포트 $PORT 사용 중"; exit 2; }
mkdir "$OUT" || exit 2; chmod 700 "$OUT"; mkdir "$OUT/field" "$OUT/central"
cp -r "$V6/candidate" "$OUT/v6candidate"; mkdir -p "$OUT/v6"; mv "$OUT/v6candidate" "$OUT/v6/candidate"
cp "$V6/integ/field/uds_relay.py" "$OUT/field/"; cp "$HERE/field/work/integ/field/agent_attach.sh" "$OUT/field/"
cp "$HERE/attach_e2e/mock_gate.py" "$HERE/attach_e2e/check.py" "$OUT/"
say() { echo "$(date +%T) $*" | tee -a "$OUT/summary.txt"; }
sha256sum "$OUT/field/"* "$OUT/mock_gate.py" "$OUT/check.py" "$OUT/v6/candidate/fleet_control/server/fleet_server/cancel_policy.py" > "$OUT/inputs.sha256"
UDS="/run/user/$(id -u)/d12e2e_$$.sock"
F="$OUT/v6/candidate/fleet_control"; PIDS=()
cleanup() { for p in "${PIDS[@]}"; do kill -TERM -- -"$p" 2>/dev/null || kill "$p" 2>/dev/null; done; sleep 1; for p in "${PIDS[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done; }
trap cleanup EXIT
(cd "$F/server" && umask 077 && PYTHONDONTWRITEBYTECODE=1 python3 -s -m fleet_server init --data-dir "$OUT/testdata" --secrets-dir "$OUT/testsecrets" --robots limo-01) > "$OUT/init.log" 2>&1 || { say "init FAILED"; exit 1; }
(cd "$F/server" && exec env PYTHONDONTWRITEBYTECODE=1 setsid nice -n 10 python3 -s -u -m fleet_server serve --data-dir "$OUT/testdata" --bind 127.0.0.1 --port $PORT --offline-after 6 --central-goal-gate) > "$OUT/server.log" 2>&1 9>&- & PIDS+=($!)
setsid python3 -I -u "$OUT/field/uds_relay.py" outside --uds "$UDS" --port $PORT > "$OUT/relay_outside.log" 2>&1 9>&- & PIDS+=($!)
PROFILE="$OUT/v6/candidate/central/fastdds_shm_local.xml"
env ROS_DOMAIN_ID=223 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE="$PROFILE" PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$OUT/roslog" \
  setsid nice -n 10 unshare -rnm bash -c 'ip link set lo up && mount --make-rprivate / && mount -t tmpfs -o size=256m,mode=1777 d12-shm /dev/shm && source /opt/ros/humble/setup.bash && exec python3 -s -u "$0" d5_central.launch.py' "$OUT/mock_gate.py" > "$OUT/central/mock_gate.log" 2>&1 9>&- & FAKE=$!; PIDS+=($FAKE)
for i in $(seq 1 60); do grep -q . <(tr '\0' ' ' < /proc/$FAKE/cmdline 2>/dev/null | grep mock_gate.py) && grep -q d5_central <(tr '\0' ' ' < /proc/$FAKE/cmdline) && [ -S "$UDS" ] && break; read -t 0.2 <> <(:); done
echo "central_graph:$FAKE" > "$OUT/central/pids.txt"; say "server, outside relay, mock central pid=$FAKE"
setsid bash "$OUT/field/agent_attach.sh" "$OUT/central" "$OUT/v6" --uds "$UDS" --port $PORT --robot-id limo-01 --token-file "$OUT/testsecrets/agent-limo-01.token" --state-dir "$OUT/agent_state" --log-dir "$OUT/attach" > "$OUT/attach.out" 2>&1 9>&- & ATT=$!; PIDS+=($ATT)
timeout 80 python3 -s -B "$OUT/check.py" "http://127.0.0.1:$PORT" "$OUT/testsecrets/admin.token" > "$OUT/check.log" 2>&1 9>&-; RC=$?
say "check rc=$RC"; tee -a "$OUT/summary.txt" < "$OUT/check.log"
kill -INT -- -"$ATT" 2>/dev/null; wait "$ATT"; ARC=$?; say "attach script exit rc=$ARC after Ctrl-C(SIGINT)"
sed 's/^/  attach: /' "$OUT/attach/attach.log" | tee -a "$OUT/summary.txt"
sleep 1; say "leftover agent/inside-relay processes: $(pgrep -fc "$OUT/field/uds_relay.py inside|$OUT/v6/candidate/fleet_control/agent|--state-dir $OUT/agent_state")"
say "end (모의 게이트, 실차 아님). socket file left: $UDS"
exit $((RC || ARC))
