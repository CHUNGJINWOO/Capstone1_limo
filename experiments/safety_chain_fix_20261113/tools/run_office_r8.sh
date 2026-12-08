#!/usr/bin/env bash
# usage: tools/run_office_r8.sh <run_id> [extra run_office_r8.py args]   (SIM_ONLY Gazebo; same environment as tools/run_office2.sh)
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../../.." && pwd)
source /opt/ros/humble/setup.bash
source "$REPO/capstone_ws/install/local_setup.bash"
source "$HOME/rmf_demos_humble/env.sh"
exec python3 "$HERE/run_office_r8.py" --run-id "$1" "${@:2}"
