#!/usr/bin/env bash
# Usage: run_isolated.sh RUN_ID DOMAIN office.py|web_office.py|faults_office.py|web_office.py
set -euo pipefail
run_id=${1:?run id required}; domain=${2:?domain required}; script=${3:-office.py}
[[ "$run_id" =~ ^[a-zA-Z0-9_-]+$ && "$domain" =~ ^[0-9]+$ ]] || exit 2
case "$script" in office.py|web_office.py|faults_office.py) ;; *) exit 2;; esac
root=$(cd "$(dirname "$0")/../.." && pwd)
cd "$root"
export SIM_RUN_ID="$run_id" SIM_DOMAIN="$domain" SIM_SCRIPT="$script"
unshare --user --map-root-user --net --mount bash -c '
set -e
mount --make-rprivate /
task_dir="$PWD/experiments/fleet_followpath_trust_20261118_N3p5"
mkdir "$task_dir/dev_source_$SIM_RUN_ID"
for dev in null zero random urandom tty; do touch "$task_dir/dev_source_$SIM_RUN_ID/$dev"; mount --bind "/dev/$dev" "$task_dir/dev_source_$SIM_RUN_ID/$dev"; done
mount -t tmpfs -o mode=755 tmpfs /dev
for dev in null zero random urandom tty; do touch "/dev/$dev"; mount --bind "$task_dir/dev_source_$SIM_RUN_ID/$dev" "/dev/$dev"; done
mkdir /dev/shm; mount -t tmpfs -o size=256m tmpfs /dev/shm
ln -s /proc/self/fd /dev/fd; touch /dev/capstone_sim_masked
ip link set lo up
source /opt/ros/humble/setup.bash
source capstone_ws/install/local_setup.bash
source "$HOME/rmf_demos_humble/env.sh"
export PYTHONDONTWRITEBYTECODE=1 CAPSTONE_PRIVATE_ROS_TEST=1
python3 "$task_dir/$SIM_SCRIPT" --run-id "$SIM_RUN_ID" --domain "$SIM_DOMAIN" --boot 45 --no-video ${SIM_EXTRA:-}
'
