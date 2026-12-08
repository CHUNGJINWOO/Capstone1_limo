#!/usr/bin/env bash
# [노트북 격리 재생] 같은 입력 bag 을 위치 추정기만 바꿔 먹인다. 실차·센서·구동 없음.
# 사용: replay.sh <입력 bag> <새 실행 이름> <변형이름:추정기(amcl|slamloc):지도폴더:x:y:yaw> …
#   PLAY_LIMIT=<초> 시험용. 변형마다 별도 net/mount/pid namespace, 전체를 /tmp/d5_vnet.lock 으로 묶는다.
# 학습 메모
#   * 입력 bag 은 tools 의 d38 filter_bag.py 로 만든다(녹화 당시 map->odom TF 와 /map 제거). map->odom 발행자는 시험 대상 하나여야 한다.
#   * amcl: map_server(map.yaml) + nav2_amcl, 매개변수는 배포 Agent 의 AMCL_KEYS 그대로.
#   * slamloc: slam_toolbox localization_slam_toolbox_node + 저장 때 직렬화한 graph.posegraph/graph.data. 지도 파일은 읽기만.
set -u
H="$(cd "$(dirname "$0")" && pwd)"; E="$(dirname "$H")"; ROOT="$(cd "$E/../.." && pwd)"
BAG="$(realpath "$1")"; NAME=$2; shift 2
OUT="$E/runs/$NAME"; PRIV="$ROOT/local_data/d41_loc_1205/$NAME"
[ ! -e "$OUT" ] && [ ! -e "$PRIV" ] || { echo "이미 있음: $NAME" >&2; exit 2; }
mkdir -p "$OUT" "$PRIV"; sha256sum "$BAG"/*.db3 > "$OUT/input.sha256"
exec 8>>/tmp/d5_vnet.lock; flock -w 3600 8 || { echo VNET_LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
PLAY="ros2 bag play $BAG --clock 100"
[ -n "${PLAY_LIMIT:-}" ] && PLAY="timeout --signal=INT $PLAY_LIMIT $PLAY"
for A in "$@"; do
  IFS=: read -r V EST MAP X Y YAW <<< "$A"
  MAP="$(realpath "$MAP")"; D="$OUT/$V"; P="$PRIV/$V"; mkdir "$D" "$P"
  (cd "$MAP" && sha256sum map.yaml map.pgm graph.posegraph graph.data) > "$D/map.sha256"
  echo "$EST $MAP $X $Y $YAW" > "$D/variant.txt"
  if [ "$EST" = amcl ]; then
    /usr/bin/python3 -I "$H/amcl_params.py" "$ROOT" "$D/amcl.yaml" || exit 1
    START="/opt/ros/humble/lib/nav2_map_server/map_server --ros-args -p yaml_filename:=$MAP/map.yaml -p use_sim_time:=true > map_server.log 2>&1 &
M=\$!
/opt/ros/humble/lib/nav2_amcl/amcl --ros-args --params-file $D/amcl.yaml > est.log 2>&1 &
EP=\$!
sleep 3
timeout 60 /opt/ros/humble/lib/nav2_util/lifecycle_bringup map_server amcl > bringup.log 2>&1; echo bringup_rc=\$?"
    PIDS="amcl:\$EP map_server:\$M"; KILL="\$EP \$M"
  else
    /usr/bin/python3 -I "$H/slamloc_params.py" "$ROOT" "$MAP/graph" "$X" "$Y" "$YAW" "$D/slamloc.yaml" || exit 1
    START="ros2 run slam_toolbox localization_slam_toolbox_node --ros-args -r __node:=slam_toolbox --params-file $D/slamloc.yaml > est.log 2>&1 &
W0=\$!
sleep 8
EP=\$(pgrep -f localization_slam_toolbox_node | tail -1)"
    PIDS="slam_toolbox:\$EP"; KILL="\$EP"
  fi
  cat > "$D/inner.sh" <<IN
set -u
ip link set lo up && ip link set lo multicast on && mount -t tmpfs tmpfs /dev/shm || exit 3
set +u; source /opt/ros/humble/setup.bash; set -u
export ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR=$P/ros_log OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
cd $D
$START
/usr/bin/python3 -B $H/record.py $P/result.npz $EST $X $Y $YAW > record.log 2>&1 &
R=\$!
sleep 4
/usr/bin/python3 -I $H/cpu.py cpu.jsonl $PIDS > cpu.log 2>&1 &
C=\$!
$PLAY > play.log 2>&1
echo play_rc=\$?
sleep 3
kill -INT \$C; wait \$C
kill -INT \$R; wait \$R; echo record_rc=\$?
kill -INT $KILL; sleep 3
IN
  env -i HOME="$P" PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 5 timeout ${REPLAY_TIMEOUT:-700} unshare -rnmpfi --mount-proc bash "$D/inner.sh" > "$D/outer.log" 2>&1 &
done
wait
flock -u 8
for A in "$@"; do V=${A%%:*}; echo "== $V"; cat "$OUT/$V/outer.log" "$OUT/$V/record.log" | grep -v INFO; done
