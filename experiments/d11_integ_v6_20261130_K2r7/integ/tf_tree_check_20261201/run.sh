#!/usr/bin/env bash
H=$(cd "$(dirname "$0")" && pwd)
exec unshare -rnm bash -c '
ip link set lo up; ip link set lo multicast on; ip route add 224.0.0.0/4 dev lo
mount -t tmpfs tmpfs /dev/shm || exit 9
source /opt/ros/humble/setup.bash; source /home/USER_NAME/school/2026-2/Capstone1_limo/capstone_ws/install/setup.bash
export ROS_DOMAIN_ID=89 ROS_LOG_DIR=$(mktemp -d) PYTHONDONTWRITEBYTECODE=1
for a in "0.0 0.03 0.0" "0.15 0.04 0.032"; do timeout 60 python3 -s -B "$1/tf_tree_check.py" $a 2>&1 | grep -v rosbag; sleep 1; done' _ "$H"
