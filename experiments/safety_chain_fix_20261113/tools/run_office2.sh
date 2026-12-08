#!/usr/bin/env bash
# usage: tools/run_office.sh <variant> <run_id> <scenario> [extra run_office2.py args]
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../../.." && pwd)
source /opt/ros/humble/setup.bash
source "$REPO/capstone_ws/install/local_setup.bash"
source "$HOME/rmf_demos_humble/env.sh"
exec python3 "$HERE/run_office2.py" --variant "$1" --run-id "$2" --scenario "$3" "${@:4}"
