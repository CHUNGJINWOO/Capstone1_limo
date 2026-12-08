#!/bin/bash
# Isolated offline SLAM replay of a recorded rosbag (no robot, no network, no operational ports). Each run gets its own ROS domain + output dir.
# usage: run_replay.sh NAME YAML_PARAMS DOMAIN OUTDIR BAG [RATE=1.0]
# YAML_PARAMS must already use scan_topic /scan_slam (see variants/). Saves map (pgm/yaml), pose graph and a TF CSV; logs slam CPU time and peak RSS.
NAME=$1; PAR=$2; DOM=$3; OUT=$4; BAG=$5; RATE=${6:-1.0}
mkdir -p $OUT; cd $OUT
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=$DOM ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1 ROS_LOG_DIR=$OUT/roslog; unset ROS_DISCOVERY_SERVER
HERE=$(cd "$(dirname "$0")" && pwd)
echo "{\"name\":\"$NAME\",\"params\":\"$PAR\",\"domain\":$DOM,\"bag\":\"$BAG\",\"rate\":$RATE,\"start\":\"$(date -Is)\"}" > run_info.json
sha256sum "$PAR" > params.sha256
setsid ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:=$PAR > slam.log 2>&1 & SL=$!
setsid python3 $HERE/tf_filter_logger.py $OUT/tf.csv --ros-args -p use_sim_time:=true > tfl.log 2>&1 & TL=$!
sleep 6
SLAMPID=$(pgrep -f "async_slam_toolbox_node.*$PAR" | head -1)
[ -z "$SLAMPID" ] && SLAMPID=$(pgrep -P $SL -f async_slam | head -1)
SLAMPID=$(pgrep -f "^/opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node" | head -1)
( while kill -0 $SLAMPID 2>/dev/null; do echo "$(date +%s.%N) $(awk '{print $14+$15}' /proc/$SLAMPID/stat) $(awk '/VmRSS/ {print $2}' /proc/$SLAMPID/status)"; sleep 5; done ) > cpu_samples.txt 2>/dev/null & SAMP=$!
ros2 bag play $BAG --clock -r $RATE --topics /scan_slam /tf /tf_static --remap /tf:=/tf_bag > play.log 2>&1
kill $SAMP 2>/dev/null
sleep 6
ps -o utime=,stime=,rss=,cputime= -p $(pgrep -f "async_slam_toolbox_node" | head -1) > slam_cpu.txt 2>/dev/null
grep -E "^(utime|stime|VmHWM)" /proc/$(pgrep -f "async_slam_toolbox_node" | head -1)/status > /dev/null 2>&1
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '$OUT/map'}}" > save_map.log 2>&1
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$OUT/graph'}" > serialize.log 2>&1
kill -INT -- -$TL 2>/dev/null; sleep 2
kill -INT -- -$SL 2>/dev/null; sleep 3; kill -TERM -- -$SL -$TL 2>/dev/null; sleep 1; kill -KILL -- -$SL -$TL 2>/dev/null
echo "{\"end\":\"$(date -Is)\"}" >> run_info.json
ls -la $OUT | head -20 > listing.txt
