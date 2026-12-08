#!/bin/bash
# Isolated Nav2 global-planner bench: map_server + planner_server (static + inflation layers copied from the real params) + static TF. Nothing from the robot.
# usage: run_planner_bench.sh NAME PLANNER_PLUGIN USE_ASTAR ALLOW_UNKNOWN DOMAIN OUTDIR MAP.yaml CASES.json
HERE=$(cd "$(dirname "$0")" && pwd)
NAME=$1; PLUG=$2; ASTAR=$3; UNK=$4; DOM=$5; OUT=$6; MAP=$7; CASES=$8
mkdir -p $OUT; cd $OUT; source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=$DOM ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1 ROS_LOG_DIR=$OUT/roslog; unset ROS_DISCOVERY_SERVER
if [ "$PLUG" = smac2d ]; then
  PL="plugin: \"nav2_smac_planner/SmacPlanner2D\"
      tolerance: 0.30
      allow_unknown: $UNK
      downsample_costmap: false
      cost_travel_multiplier: 2.0
      max_iterations: 1000000
      max_on_approach_iterations: 1000
      use_final_approach_orientation: false"
else
  PL="plugin: \"nav2_navfn_planner/NavfnPlanner\"
      tolerance: 0.30
      use_astar: $ASTAR
      allow_unknown: $UNK"
fi
cat > params.yaml <<YAML
planner_server:
  ros__parameters:
    expected_planner_frequency: 5.0
    use_sim_time: false
    planner_plugins: ["GridBased"]
    GridBased:
      $PL
global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 1.0
      publish_frequency: 1.0
      global_frame: map
      robot_base_frame: base_footprint
      use_sim_time: false
      robot_radius: 0.18
      resolution: 0.05
      transform_tolerance: 0.5
      track_unknown_space: true
      plugins: ["static_layer", "inflation_layer"]
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_subscribe_transient_local: True
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 7.5
        inflation_radius: 0.28
      always_send_full_costmap: True
YAML
sha256sum params.yaml > params.sha256
setsid ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=$MAP > map_server.log 2>&1 & A=$!
setsid ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 map base_footprint > tf.log 2>&1 & B=$!
setsid ros2 run nav2_planner planner_server --ros-args --params-file params.yaml > planner.log 2>&1 & C=$!
setsid ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -p autostart:=true -p node_names:="['map_server','planner_server']" > lm.log 2>&1 & D=$!
sleep 12
python3 -s $HERE/planner_bench.py $CASES $OUT/result.json --map $MAP > bench.log 2>&1
kill -INT -- -$D -$C -$B -$A 2>/dev/null; sleep 2; kill -TERM -- -$D -$C -$B -$A 2>/dev/null; sleep 1; kill -KILL -- -$D -$C -$B -$A 2>/dev/null
tail -2 bench.log
