#!/bin/bash
# usage: run.sh <run_id> <ROS_DOMAIN_ID> [--no-shim]   (isolated: ROS_LOCALHOST_ONLY=1; pick an unused domain 0-232)
set -eu; HERE=$(cd "$(dirname "$0")" && pwd); ROOT=$(cd "$HERE/../.." && pwd)
set +u; source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"; source "$HOME/rmf_demos_humble/env.sh"; set -u
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$2 NODE_PATH=${NODE_PATH:-/home/USER_NAME/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules}
bash "$ROOT/fleet_control/rmf_adapter/rmf_map_shim/build.sh" >/dev/null
exec python3 -u "$HERE/run_e2e.py" "$1" "${@:3}"
