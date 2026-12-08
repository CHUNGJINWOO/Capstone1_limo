#!/usr/bin/env bash
# Central SLAM rosbag 재생 시험 1회 실행 (노트북 전용, 실차·실제 네트워크 미사용).
#
# 무엇을: LIMO에서 기록한 rosbag의 센서 입력(/scan, /scan_slam, /tf_static)만 재생하고, 나머지 추정·지도 작성을
#        노트북(Central)에서 다시 계산한다: F4 ICP(/scan → /odometry/lidar_odom) → odom_tf_relay(odom→base_footprint
#        TF, /odom_nav2) → slam_toolbox(map→odom TF, /map).
# 왜 /tf·/map·/odom_nav2는 재생하지 않나: 그 값들은 LIMO의 추정기·SLAM이 이미 만든 결과다. 같이 재생하면 같은 TF 간선
#        (map→odom, odom→base_footprint)을 두 곳이 발행하게 되어 TF 발행 권한(단일 발행자 원칙)이 깨진다. 비교 기준으로만
#        분석 단계에서 원본 bag에서 읽는다.
# 격리: `unshare -rn`으로 루프백만 있는 네트워크 네임스페이스를 만들어 그 안에서만 DDS 통신한다 → 실제 Wi-Fi·Tailscale,
#        다른 에이전트의 ROS 2 그래프와 섞이지 않는다. 기본 RMW(Fast DDS)·전역 설정은 바꾸지 않는다(환경 변수는 이 프로세스에만).
# 원본 보호: 원본 bag이 아니라 해시를 대조한 사본($BAG)을 연다. 원본 해시는 실행 전후 별도로 비교한다.
#
# 사용: run_replay.sh <bag_copy_dir> <out_dir> [rate]
set -euo pipefail
BAG=${1:?bag copy dir}; OUT=${2:?out dir}; RATE=${3:-1.0}
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../../capstone_ws" && pwd)
mkdir -p "$OUT"
[ -e "$OUT/out_bag" ] && { echo "out_bag exists in $OUT — use a new run dir (never overwrite)"; exit 3; }

# 현장 런치(drive.launch.py)와 같게: slam_toolbox 입력만 /scan_slam(244빔 정규화본)으로 바꾼 파라미터 사본.
SRC_PARAMS="$WS/src/limo_capstone/config/integrated_slam_params.yaml"
sed 's#^\(\s*scan_topic:\s*\).*#\1/scan_slam#' "$SRC_PARAMS" > "$OUT/slam_params_used.yaml"
diff "$SRC_PARAMS" "$OUT/slam_params_used.yaml" > "$OUT/slam_params.diff" || true

cat > "$OUT/inner.sh" <<'INNER'
set -o pipefail  # -u는 쓰지 않음: ROS setup.bash가 정의되지 않은 변수를 참조
ip link set lo up
source /opt/ros/humble/setup.bash
source "$WS/install/dist/local_setup.bash"
export ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1
export RCUTILS_LOGGING_BUFFERED_STREAM=1
L=$WS/install/dist/limo_capstone/lib/limo_capstone
pids=()
start() { local name=$1; shift; "$@" > "$OUT/$name.log" 2>&1 & pids+=($!); echo "$name $!" >> "$OUT/pids.txt"; }

start f4    "$L/lidar_scan_matcher_odom_node" --ros-args -p use_sim_time:=true
start relay "$L/odom_tf_relay_node" --ros-args -p use_sim_time:=true -p active_odom_topic:=/odometry/lidar_odom \
            -p nav2_odom_topic:=/odom_nav2 -p odom_frame:=odom -p base_frame:=base_footprint
start slam  /opt/ros/humble/lib/slam_toolbox/async_slam_toolbox_node --ros-args --params-file "$OUT/slam_params_used.yaml" -p use_sim_time:=true
# 출력 기록: 수신 시각은 벽시계(기본) → /clock 기록과 대조해 Data Age를 계산한다.
start rec   ros2 bag record -o "$OUT/out_bag" /clock /scan /odometry/lidar_odom /odom_nav2 /tf /tf_static /diagnostics/f4_latency /map_metadata
sleep 4
python3 "$HERE/proc_sampler.py" "$OUT/proc.csv" f4=lidar_scan_matcher_odom relay=odom_tf_relay slam=async_slam_toolbox play=ros2\ bag\ play rec=ros2\ bag\ record &
SAMPLER=$!
( sleep 60; ros2 topic info /tf -v --no-daemon > "$OUT/topic_info_tf.txt" 2>&1; ros2 topic info /tf_static -v --no-daemon > "$OUT/topic_info_tf_static.txt" 2>&1;
  ros2 node list --no-daemon > "$OUT/node_list.txt" 2>&1 ) &
date +%s.%N > "$OUT/play_start_wall.txt"
ros2 bag play "$BAG" --clock 100 -r "$RATE" --disable-keyboard-controls --topics /scan /scan_slam /tf_static > "$OUT/play.log" 2>&1
echo "play exit $?" >> "$OUT/play.log"
date +%s.%N > "$OUT/play_end_wall.txt"
sleep 3
# 지도 저장(시험 출력 폴더에만). map_saver는 /map(transient local)을 받는다.
timeout 30 ros2 run nav2_map_server map_saver_cli -f "$OUT/central_map" --ros-args -p use_sim_time:=true > "$OUT/map_saver.log" 2>&1
echo "map_saver exit $?" >> "$OUT/map_saver.log"
timeout 30 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$OUT/central_posegraph'}" > "$OUT/serialize.log" 2>&1
kill $SAMPLER 2>/dev/null
for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done
sleep 5
for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null; done
wait 2>/dev/null
echo done
INNER
export WS OUT BAG RATE HERE
unshare -rn bash "$OUT/inner.sh" > "$OUT/inner.log" 2>&1
echo "run finished: $OUT"
