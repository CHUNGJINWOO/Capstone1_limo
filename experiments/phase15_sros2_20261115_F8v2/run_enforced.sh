#!/usr/bin/env bash
# Execute only once in a new output directory, with a test-only keystore.
set -e
out=$(cd "$(dirname "$0")" && pwd)
cd "$(git rev-parse --show-toplevel)"
trial=$(cat "$out/temp_keystore_path.txt")
if [[ ${CAPSTONE_PRIVATE_ROS_TEST:-} != 1 ]]; then
  exec unshare --user --map-root-user --net --mount env CAPSTONE_PRIVATE_ROS_TEST=1 bash "$out/run_enforced.sh"
fi
mount -t tmpfs -o size=64m tmpfs /dev/shm
ip link set lo up
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE="$trial/keystore"
{ echo "network=$(readlink /proc/self/ns/net)"; ip -o link show; findmnt -T /dev/shm -o TARGET,FSTYPE,OPTIONS; echo "domain=$ROS_DOMAIN_ID rmw=$RMW_IMPLEMENTATION security=$ROS_SECURITY_ENABLE strategy=$ROS_SECURITY_STRATEGY"; } >"$out/environment.log"
python3 "$out/probe.py" server >"$out/server.log" 2>&1 & spid=$!
trap 'kill "$spid" 2>/dev/null || true; wait "$spid" 2>/dev/null || true' EXIT
sleep 2
python3 "$out/probe.py" agent >"$out/agent.log" 2>&1 & apid=$!
python3 "$out/probe.py" other >"$out/other.log" 2>&1 & opid=$!
sleep 2
set +e
timeout 9s python3 "$out/probe.py" goal >"$out/unauthorized_goal.log" 2>&1; echo "unauthorized_goal=$?" >"$out/exits.log"
timeout 9s python3 "$out/probe.py" cancel >"$out/unauthorized_cancel.log" 2>&1; echo "unauthorized_cancel=$?" >>"$out/exits.log"
timeout 9s python3 "$out/probe.py" bad_enclave >"$out/bad_enclave.log" 2>&1; echo "bad_enclave=$?" >>"$out/exits.log"
wait "$apid"; echo "agent=$?" >>"$out/exits.log"
wait "$opid"; echo "other=$?" >>"$out/exits.log"
