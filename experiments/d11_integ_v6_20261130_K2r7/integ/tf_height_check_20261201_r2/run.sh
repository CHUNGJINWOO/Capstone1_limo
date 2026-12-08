#!/usr/bin/env bash
# 전용 netns·전용 /dev/shm에서 사례별로 한 번씩 실행한다(실차·호스트 그래프와 분리).
H=$(cd "$(dirname "$0")" && pwd)
exec unshare -rnm bash -c '
ip link set lo up; ip link set lo multicast on; ip route add 224.0.0.0/4 dev lo
mount -t tmpfs tmpfs /dev/shm || exit 9
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=88 ROS_LOG_DIR=$(mktemp -d)
H="$1"
for c in "field_z000 0.0" "z0145 0.145" "z0160 0.160" "field_z000_srcmin 0.0 -0.2 -" "field_z000_layermin 0.0 - -0.2" "field_z000_bothmin 0.0 -0.2 -0.2" "field_z000_r2 0.0" "z0145_r2 0.145"; do
  timeout 60 python3 -s -B "$H/costmap_height_test.py" $c 2>&1 | grep -E "CASE=|Error|error" ; sleep 1
done' _ "$H"
