#!/usr/bin/env bash
# usage: tools/run_cliff_r9_isolated.sh RUN_ID DOMAIN [run_cliff_r10.py args...]
# Same isolation as experiments/cliff_gazebo_20261117_P4d8/run_isolated.sh (copied, not modified): private user/net/mount namespace,
# loopback only, /dev replaced by a tmpfs with null/zero/random/urandom/tty only (no serial / motor device reachable), own /dev/shm.
set -euo pipefail
run_id=${1:?run id required}; domain=${2:?domain required}; shift 2
[[ "$run_id" =~ ^[a-zA-Z0-9_-]+$ && "$domain" =~ ^[0-9]+$ ]] || exit 2
ws=$(cd "$(dirname "$0")/.." && pwd); root=$(cd "$ws/../.." && pwd)
devsrc="$ws/runs/gate_r10_residual_20261117/dev_source_$run_id"; mkdir -p "$ws/runs/gate_r10_residual_20261117"
export SIM_RUN_ID="$run_id" SIM_DOMAIN="$domain" SIM_WS="$ws" SIM_DEVSRC="$devsrc" SIM_ROOT="$root"
export SIM_ARGS="$*"
cd "$root"
unshare --user --map-root-user --net --mount bash -c '
set -e
mount --make-rprivate /
mkdir "$SIM_DEVSRC"
for dev in null zero random urandom tty; do touch "$SIM_DEVSRC/$dev"; mount --bind "/dev/$dev" "$SIM_DEVSRC/$dev"; done
mount -t tmpfs -o mode=755 tmpfs /dev
for dev in null zero random urandom tty; do touch "/dev/$dev"; mount --bind "$SIM_DEVSRC/$dev" "/dev/$dev"; done
mkdir /dev/shm; mount -t tmpfs -o size=512m tmpfs /dev/shm
ln -s /proc/self/fd /dev/fd; touch /dev/capstone_sim_masked
ip link set lo up
source /opt/ros/humble/setup.bash
source capstone_ws/install/local_setup.bash
source "$HOME/rmf_demos_humble/env.sh"
export PYTHONDONTWRITEBYTECODE=1 CAPSTONE_PRIVATE_ROS_TEST=1
python3 "$SIM_WS/tools/run_cliff_r10.py" --run-id "$SIM_RUN_ID" --domain "$SIM_DOMAIN" --no-video $SIM_ARGS
'
