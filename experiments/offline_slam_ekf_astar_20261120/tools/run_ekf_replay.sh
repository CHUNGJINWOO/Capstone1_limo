#!/bin/bash
# Isolated EKF replay: same recorded /odom, /imu, /odometry/lidar_odom fed to F1b (ekf_tuned.yaml) and F5_improved (fusion_f5_improved.yaml) robot_localization nodes.
# usage: run_ekf_replay.sh NAME BAG DOMAIN OUTDIR [F1B_YAML] [F5_YAML]
NAME=$1; BAG=$2; DOM=$3; OUT=$4
REPO=$(cd "$(dirname "$0")/../../.." && pwd); CFG=$REPO/capstone_ws/src/limo_capstone/config
F1B=${5:-$CFG/ekf_tuned.yaml}; F5=${6:-$CFG/fusion_f5_improved.yaml}
mkdir -p $OUT; cd $OUT
source /opt/ros/humble/setup.bash; source $REPO/capstone_ws/install/setup.bash
export ROS_DOMAIN_ID=$DOM ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1 ROS_LOG_DIR=$OUT/roslog; unset ROS_DISCOVERY_SERVER
HERE=$(cd "$(dirname "$0")" && pwd)
sha256sum $F1B $F5 > configs.sha256
setsid ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_f1b_node --params-file $F1B -p use_sim_time:=true -r odometry/filtered:=/odometry/ekf_tuned > f1b.log 2>&1 & A=$!
setsid ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_f5_improved_node --params-file $F5 -p use_sim_time:=true -r odometry/filtered:=/odometry/f5_improved > f5.log 2>&1 & B=$!
setsid python3 $HERE/odom_logger.py $OUT/odom.csv /odom /odometry/lidar_odom /odometry/ekf_tuned /odometry/f5_improved --ros-args -p use_sim_time:=true > logger.log 2>&1 & C=$!
sleep 5
ros2 bag play $BAG --clock -r ${RATE:-1.0} --topics /odom /imu /odometry/lidar_odom /tf /tf_static > play.log 2>&1
sleep 4
kill -INT -- -$A -$B -$C 2>/dev/null; sleep 2; kill -TERM -- -$A -$B -$C 2>/dev/null; sleep 1; kill -KILL -- -$A -$B -$C 2>/dev/null
wc -l odom.csv > rows.txt
