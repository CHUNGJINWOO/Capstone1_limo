#!/bin/bash
set -e
root="$(cd "$(dirname "$0")/../.." && pwd)"
run="$root/experiments/lift_door_diagnosis_20261117_R4e1"
case "${1:-}" in baseline|supervisor1|supervisor2) mode="$1";; *) exit 2;; esac
if [ -e "$run/${mode}.probe.log" ]; then echo 'existing log; refusing overwrite' >&2; exit 2; fi
source /opt/ros/humble/setup.bash
source "$HOME/rmf_demos_humble/env.sh"
export ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1 IGN_PARTITION="lift_diag_R4e1_${mode}"
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH="$HOME/rmf_demos_humble/prefix/opt/ros/humble/lib/rmf_building_sim_gz_plugins:$HOME/rmf_demos_humble/prefix/opt/ros/humble/lib/rmf_robot_sim_gz_plugins"
export IGN_GAZEBO_RESOURCE_PATH="$HOME/rmf_demos_humble/ws/build/rmf_demos_maps/maps/clinic_ign/models:$HOME/rmf_demos_humble/models"
export HOME="$run/${mode}_home" XDG_CACHE_HOME="$run/${mode}_home/cache" ROS_LOG_DIR="$run/${mode}_roslogs"
mkdir -p "$HOME" "$XDG_CACHE_HOME" "$ROS_LOG_DIR"
ign gazebo -s -r "$run/clinic_joint_observed.world" >"$run/${mode}.gazebo.log" 2>&1 & gp=$!
sp=''; jp=''
cleanup(){ [ -z "$jp" ] || kill "$jp" 2>/dev/null || true; [ -z "$sp" ] || kill "$sp" 2>/dev/null || true; kill "$gp" 2>/dev/null || true; wait 2>/dev/null || true; }
trap cleanup EXIT
if [ "$mode" != baseline ]; then ros2 run rmf_fleet_adapter door_supervisor >"$run/${mode}.supervisor.log" 2>&1 & sp=$!; fi
# Gazebo transport joint data is an independent physics observation, not ROS DoorState.
( sleep 14; timeout 35 ign topic -e -t /world/sim_world/model/ShaftDoor_lift_1_L2_lift_1_door/joint_state >"$run/${mode}.joints.log" 2>&1 || true ) & jp=$!
python3 "$run/probe.py" >"$run/${mode}.probe.log" 2>&1
