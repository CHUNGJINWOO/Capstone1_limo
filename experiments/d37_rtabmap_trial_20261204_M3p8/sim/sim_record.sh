#!/usr/bin/env bash
# [노트북, 모의 전용] Office 월드를 RGB-D 로봇으로 배회하며 record.sh 형식의 기록 + 참값 궤적을 만든다. 실차에 닿지 않는다.
# 사용: sim_record.sh <아직 없는 결과 폴더(local_data 아래 권장)> [모의 주행 초, 기본 150]
# 환경: EKF=1 이면 바퀴 odom + 모의 IMU 를 배포 묶음의 입력 관문 + robot_localization(noaccel 설정)에 넣어 /odometry/filtered 를 만든다.
set -eo pipefail
S="$(cd "$(dirname "$0")" && pwd)"; H="$(dirname "$S")"; ROOT="$(cd "$H/../.." && pwd)"; OUT="${1:?새 폴더}"; SEC="${2:-150}"
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 2; }; mkdir -p "$OUT/roslog"; OUT="$(realpath "$OUT")"
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$OUT/roslog" PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
export IGN_PARTITION="d37_$$" IGN_IP=127.0.0.1 EKF="${EKF:-0}"
RMF="${RMF_DEMOS_HOME:-$HOME/rmf_demos_humble}"; WORLD="$ROOT/experiments/office_limo_sim_20261113/office_limo.world"
export IGN_GAZEBO_RESOURCE_PATH="$ROOT/capstone_ws/src/limo_capstone/models:$ROOT/capstone_ws/install/limo_description/share:$(dirname "$WORLD"):$RMF/models:$RMF/ws/install/rmf_demos_assets/share/rmf_demos_assets/models:$RMF/ws/install/rmf_demos_maps/share/rmf_demos_maps/maps/office/models"
exec 8>>/tmp/d5_vnet.lock; flock -w "${LOCK_WAIT:-3600}" 8 || exit 75
timeout -s INT -k 20 $((SEC*4 + 150)) unshare -rnm bash -c '
  set -eo pipefail
  ip link set lo up; ip link set lo multicast on; mount -t tmpfs -o size=2g tmpfs /dev/shm
  S="$0"; H="$1"; ROOT="$2"; OUT="$3"; SEC="$4"; WORLD="$5"
  set +u; source /opt/ros/humble/setup.bash; source "$ROOT/capstone_ws/install/setup.bash"
  P=(); run() { setsid "$@" & P+=($!); }
  trap "for p in \${P[@]}; do kill -INT -- -\$p 2>/dev/null || true; done; sleep 4; for p in \${P[@]}; do kill -KILL -- -\$p 2>/dev/null || true; done" EXIT
  __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia run ign gazebo -r -s "$WORLD" -v 2 > "$OUT/gazebo.log" 2>&1
  sleep 6
  ros2 run ros_gz_sim create -world sim_world -file "$S/model_rgbd.sdf" -name limo -x 10.09 -y -6.98 -z 0.05 -Y 0.0 > "$OUT/create.log" 2>&1
  run ros2 run ros_gz_bridge parameter_bridge "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock" "/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist" \
    "/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry" "/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan" \
    "/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU" "/camera/rgbd/image@sensor_msgs/msg/Image[ignition.msgs.Image" "/camera/rgbd/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image" \
    "/world/sim_world/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V" \
    --ros-args -r /cmd_vel:=/sim/drive_cmd -r /odom:=/odom_gz -r /scan:=/scan_gz -r /imu:=/imu_gz -r /world/sim_world/dynamic_pose/info:=/gz/dynamic_pose_info > "$OUT/bridge.log" 2>&1
  MODE=""; [ "$EKF" = 1 ] && MODE=ekf
  run python3 -s -B "$S/sim_adapter.py" "$OUT/truth.tum" 10.09 -6.98 0.0 $MODE > "$OUT/adapter.log" 2>&1
  if [ "$EKF" = 1 ]; then
    run python3 -s -B "$ROOT/experiments/d28_light_onboard_20261202_L1a0/deploy/dist/afternoon_1202_1530/localization/ekf_gate/ekf_input_gate_node.py" --ros-args -p use_sim_time:=true > "$OUT/gate.log" 2>&1
    run ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node --params-file "$ROOT/experiments/d28_light_onboard_20261202_L1a0/uart_recovery_1203/ekf/ekf_light_noaccel.yaml" -p use_sim_time:=true > "$OUT/ekf.log" 2>&1
  fi
  run python3 -s -B "$H/tools/record_relay.py" record --hz 5 > "$OUT/relay.log" 2>&1
  sleep 8
  run ros2 bag record --use-sim-time -o "$OUT/bag" /rec/rgb/compressed /rec/depth/compressed /rec/camera_info /rec/status /scan /odometry/filtered /odom /imu /localization/status /tf /tf_static > "$OUT/bag.log" 2>&1
  sleep 5
  python3 -s -B "$S/wander.py" "$SEC" > "$OUT/wander.log" 2>&1
  sleep 3
' "$S" "$H" "$ROOT" "$OUT" "$SEC" "$WORLD" || echo "sim rc=$?"
n=$(set +u; source /opt/ros/humble/setup.bash; ros2 bag info "$OUT/bag" 2>/dev/null | grep -F /rec/depth/compressed | grep -o 'Count: [0-9]*' | grep -o '[0-9]*' || echo 0)
echo "압축 깊이 장면 ${n:-0}개, 참값 줄 $(wc -l < "$OUT/truth.tum" 2>/dev/null || echo 0)"; [ "${n:-0}" -gt 0 ] || exit 4
echo "SIM_RECORD_OK $OUT"
