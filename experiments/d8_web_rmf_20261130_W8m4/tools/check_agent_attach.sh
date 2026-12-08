#!/usr/bin/env bash
# agent_attach.sh의 앞단 검사와 --dry-run만 확인한다(가짜 Central: 격리 namespace의 sleep 프로세스). ROS·Agent·중계 미실행.
set -u
HERE=$(cd "$(dirname "$0")/.." && pwd); V6=$(cd "$HERE/../d11_integ_v6_20261130_K2r7" && pwd)
T=$(mktemp -d "${SCRATCH:?}/attach.XXXXXX"); mkdir -p $T/field $T/out $T/bad; cp "$HERE/field/work/integ/field/agent_attach.sh" "$V6/integ/field/uds_relay.py" $T/field/
(cd $T && python3 -I -c "import socket; s=socket.socket(socket.AF_UNIX); s.bind('r.sock')"); printf x > $T/tok; chmod 600 $T/tok
PROFILE="$V6/candidate/central/fastdds_shm_local.xml"
env ROS_DOMAIN_ID=223 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=0 FASTRTPS_DEFAULT_PROFILES_FILE="$PROFILE" \
  unshare -rnm bash -c 'ip link set lo up; exec python3 -I -c "import time; time.sleep(25)" d5_central.launch.py' & FAKE=$!
sleep_pid=$FAKE; for i in $(seq 1 40); do tr '\0' ' ' < /proc/$sleep_pid/cmdline 2>/dev/null | grep -q d5_central && break; read -t 0.1 <> <(:) ; done
echo "central_graph:$FAKE" > $T/out/pids.txt; echo "central_graph:$$" > $T/bad/pids.txt
A=(--uds $T/r.sock --port 18480 --robot-id limo-01 --token-file $T/tok --state-dir $T/state --log-dir "$HERE/logs/attach_dryrun_never_created_$$")
echo "== ok dry-run"; bash $T/field/agent_attach.sh $T/out "$V6" "${A[@]}" --dry-run; echo rc=$?
echo "== host-namespace pid refused"; bash $T/field/agent_attach.sh $T/bad "$V6" "${A[@]}" --dry-run; echo rc=$?
python3 -I -c "import time; time.sleep(8)" d5_central.launch.py & HOSTP=$!; mkdir -p $T/host; echo "central_graph:$HOSTP" > $T/host/pids.txt
echo "== host-namespace graph refused"; env ROS_DOMAIN_ID=1 bash $T/field/agent_attach.sh $T/host "$V6" "${A[@]}" --dry-run; echo rc=$?; kill $HOSTP 2>/dev/null
echo "== bad token mode"; chmod 644 $T/tok; bash $T/field/agent_attach.sh $T/out "$V6" "${A[@]}" --dry-run; echo rc=$?; chmod 600 $T/tok
echo "== no socket"; bash $T/field/agent_attach.sh $T/out "$V6" --uds $T/none.sock "${A[@]:2}" --dry-run; echo rc=$?
echo "== nsenter env visible"; nsenter -t $FAKE --user --net --mount --preserve-credentials -- env --default-signal=INT ip -o link show | awk '{print $2}' | tr '\n' ' '; echo
kill $FAKE 2>/dev/null; wait $FAKE 2>/dev/null; echo done
