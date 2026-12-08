#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
RUN="$ROOT/experiments/rmf_multifloor_20261117_M2q7"
source /opt/ros/humble/setup.bash
source "$HOME/rmf_demos_humble/env.sh"
set -u
export ROS_DOMAIN_ID=215 ROS_LOCALHOST_ONLY=1 IGN_PARTITION=capstone_multifloor_M2q7
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$HOME/rmf_demos_humble/prefix/opt/ros/humble/lib/rmf_building_sim_gz_plugins:$HOME/rmf_demos_humble/prefix/opt/ros/humble/lib/rmf_robot_sim_gz_plugins"
export IGN_GAZEBO_RESOURCE_PATH="$HOME/rmf_demos_humble/ws/build/rmf_demos_maps/maps/clinic_ign/models:$HOME/rmf_demos_humble/models"
export HOME="$RUN/runtime_home" XDG_CACHE_HOME="$RUN/runtime_home/cache" ROS_LOG_DIR="$RUN/ros_logs"
mkdir -p "$HOME" "$XDG_CACHE_HOME" "$ROS_LOG_DIR"
ign gazebo -s -r "$RUN/clinic_two_floor_one_lift_v2.world" >"$RUN/gazebo_v3.log" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
python3 "$RUN/lift_probe_v3.py" >"$RUN/lift_probe_v3.log" 2>&1
