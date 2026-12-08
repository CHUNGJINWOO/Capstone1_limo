#!/bin/bash
# usage: verify.sh <run output dir> <ROS_DOMAIN_ID>   re-runs verify_bag.py on an existing run (read-only on the bag)
set -eu; HERE=$(cd "$(dirname "$0")" && pwd); ROOT=$(cd "$HERE/../.." && pwd)
set +u; source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"; source "$HOME/rmf_demos_humble/env.sh"; set -u
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$2 PYTHONDONTWRITEBYTECODE=1
exec python3 -u "$HERE/verify_bag.py" "$1"
