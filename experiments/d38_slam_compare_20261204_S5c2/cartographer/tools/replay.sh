#!/usr/bin/env bash
# [노트북 격리 재생] 녹화 bag 을 cartographer_node 에 설정(lua)만 바꿔 먹인다. 변형마다 별도 net namespace(바깥 DDS 와 단절).
# 사용: replay.sh <원본 bag 폴더> <새 실행 이름> <lua 이름(.lua 제외)…>
#   로그: ../runs/<이름>/ · 지도·bag·npz(비공개, Git 제외): local_data/d38_slam_1204/cartographer/<이름>/
#   PLAY_LIMIT=<초> 이면 그 시간만 재생(시험용). 변형들은 병렬로 돈다(CPU 값은 병렬 실행 상태의 값).
set -u
H="$(cd "$(dirname "$0")" && pwd)"; C="$(dirname "$H")"; ROOT="$(cd "$C/../../.." && pwd)"
SRC="$(realpath "$1")"; NAME="$2"; shift 2
OUT="$C/runs/$NAME"; PRIV="$ROOT/local_data/d38_slam_1204/cartographer/$NAME"
[ ! -e "$OUT" ] && [ ! -e "$PRIV" ] || { echo "이미 있는 실행 이름: $NAME" >&2; exit 2; }
mkdir -p "$OUT" "$PRIV"
for V in "$@"; do [ -f "$C/config/$V.lua" ] || { echo "설정 없음: $V" >&2; exit 2; }; done
exec 8>>/tmp/d5_vnet.lock; flock -w 3600 8 || { echo VNET_LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
date -Is > "$OUT/lock_acquired.txt"
bash -c "source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 /usr/bin/python3 -B $H/filter_bag.py $SRC $PRIV/input replay" > "$OUT/filter.log" 2>&1 || { echo FILTER_FAIL; cat "$OUT/filter.log"; exit 1; }
PLAY="ros2 bag play $PRIV/input --clock 100"
[ -n "${PLAY_LIMIT:-}" ] && PLAY="timeout --signal=INT $PLAY_LIMIT $PLAY"
for V in "$@"; do
  mkdir "$OUT/$V" "$PRIV/$V"
  cp "$C/config/$V.lua" "$OUT/$V/"
  cat > "$OUT/$V/inner.sh" <<IN
set -u
ip link set lo up && ip link set lo multicast on && mount -t tmpfs tmpfs /dev/shm || exit 3
set +u; source /opt/ros/humble/setup.bash; set -u
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR=$OUT/$V/ros_log OMP_NUM_THREADS=2
cd $OUT/$V
L=/opt/ros/humble/lib/cartographer_ros
\$L/cartographer_node -configuration_directory $C/config -configuration_basename $V.lua -save_state_filename $PRIV/$V/final.pbstream \
    --ros-args -p use_sim_time:=true -r odom:=/odometry/filtered > carto.log 2>&1 &
CN=\$!
\$L/cartographer_occupancy_grid_node -resolution 0.05 -publish_period_sec 1.0 --ros-args -p use_sim_time:=true -r map:=/map_carto > grid.log 2>&1 &
OG=\$!
/usr/bin/python3 -B $C/field/carto_map_adapter.py > adapter.log 2>&1 &
AD=\$!
/usr/bin/python3 -B $H/watch.py $PRIV/$V/result.npz > watch.log 2>&1 &
W=\$!
sleep 5
(sleep 40; ros2 topic info -v /map --no-daemon > graph_map.txt 2>&1; ros2 topic info -v /tf --no-daemon > graph_tf.txt 2>&1) &
G=\$!
$PLAY > play.log 2>&1
echo play_rc=\$?
wait \$G
sleep 5
cpu() { /usr/bin/python3 -I - \$1 \$2 <<'PY'
import os, sys
s = open('/proc/%s/stat' % sys.argv[2]).read().rsplit(')', 1)[1].split()
hz = os.sysconf('SC_CLK_TCK')
st = dict(l.split(':', 1) for l in open('/proc/%s/status' % sys.argv[2]) if ':' in l)
print(sys.argv[1], 'cpu_s=%.1f' % ((int(s[11]) + int(s[12])) / hz), 'peak_rss_mb=%.0f' % (int(st['VmHWM'].split()[0]) / 1024))
PY
}
{ cpu cartographer_node \$CN; cpu occupancy_grid_node \$OG; cpu adapter \$AD; } > cpu.txt 2>&1
kill -INT \$W; wait \$W; echo watch_rc=\$?
CARTO_USE_SIM_TIME=false bash $C/field/save_carto_map.sh $PRIV/$V/saved > save.log 2>&1; echo save_rc=\$?
kill -INT \$OG \$AD
kill -INT \$CN; wait \$CN; echo carto_rc=\$?
\$L/cartographer_pbstream_to_ros_map -pbstream_filename $PRIV/$V/final.pbstream -map_filestem $PRIV/$V/final_optimized -resolution 0.05 > pbstream2map.log 2>&1; echo pbstream2map_rc=\$?
IN
  env -i HOME="$PRIV/$V" PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 5 timeout ${REPLAY_TIMEOUT:-1700} unshare -rnmpfi --mount-proc bash "$OUT/$V/inner.sh" > "$OUT/$V/outer.log" 2>&1 &
done
wait
date -Is > "$OUT/lock_released.txt"
flock -u 8
for V in "$@"; do echo "== $V"; cat "$OUT/$V/outer.log" "$OUT/$V/watch.log" "$OUT/$V/cpu.txt" "$OUT/$V/save.log"; done
