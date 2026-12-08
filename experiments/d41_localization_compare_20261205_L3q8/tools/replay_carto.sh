#!/usr/bin/env bash
# [노트북 격리] Cartographer: ① 같은 bag 으로 pbstream 을 만들고(맵핑) ② 그것을 얼려 같은 bag 으로 pure localization. 사용: replay_carto.sh <입력 bag> <새 실행 이름>
# 학습 메모: 실차 저장 지도에는 pbstream 이 없어 같은 기록의 자기 지도만 시험할 수 있다. 같은 자료로 만들고 같은 자료로 찾으므로
#   '동작 확인과 자원 사용량'이지 위치 추정 능력의 비교가 아니다. 시작 자세는 지도 원점(기록 시작점)이라 초기 위치 시험도 아니다.
set -u
H="$(cd "$(dirname "$0")" && pwd)"; E="$(dirname "$H")"; ROOT="$(cd "$E/../.." && pwd)"
BAG="$(realpath "$1")"; NAME=$2; OUT="$E/runs/$NAME"; PRIV="$ROOT/local_data/d41_loc_1205/$NAME"
[ ! -e "$OUT" ] && [ ! -e "$PRIV" ] || { echo "이미 있음: $NAME" >&2; exit 2; }
mkdir -p "$OUT/build" "$OUT/self_carto_p0" "$PRIV/build" "$PRIV/self_carto_p0" "$PRIV/map"
exec 8>>/tmp/d5_vnet.lock; flock -w 3600 8 || { echo VNET_LOCK_BUSY; exit 75; }
L=/opt/ros/humble/lib/cartographer_ros
inner() {   # <폴더> <lua> <추가 인자> <재생 뒤 명령 파일>
  cat > "$1/inner.sh" <<IN
set -u
ip link set lo up && ip link set lo multicast on && mount -t tmpfs tmpfs /dev/shm || exit 3
set +u; source /opt/ros/humble/setup.bash; set -u
export ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR=$PRIV/ros_log OMP_NUM_THREADS=2
cd $1
$L/cartographer_node -configuration_directory $E/config -configuration_basename $2 $3 --ros-args -p use_sim_time:=true -r odom:=/odometry/filtered > carto.log 2>&1 &
CN=\$!
$4
sleep 3
kill -INT \$CN; wait \$CN; echo carto_rc=\$?
IN
  env -i HOME="$PRIV" PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 5 timeout 800 unshare -rnmpfi --mount-proc bash "$1/inner.sh" > "$1/outer.log" 2>&1
}
inner "$OUT/build" carto_map.lua "-save_state_filename $PRIV/build/state.pbstream" "sleep 5; ros2 bag play $BAG --clock 100 > play.log 2>&1; echo play_rc=\$?; sleep 5"
[ -s "$PRIV/build/state.pbstream" ] || { echo BUILD_FAIL; cat "$OUT/build/outer.log"; exit 1; }
bash -c "source /opt/ros/humble/setup.bash; $L/cartographer_pbstream_to_ros_map -pbstream_filename $PRIV/build/state.pbstream -map_filestem $PRIV/map/map -resolution 0.05" > "$OUT/build/to_map.log" 2>&1
sha256sum "$PRIV/build/state.pbstream" > "$OUT/build/pbstream.sha256"
echo "carto $PRIV/map 0 0 0" > "$OUT/self_carto_p0/variant.txt"
inner "$OUT/self_carto_p0" carto_loc.lua "-load_state_filename $PRIV/build/state.pbstream -load_frozen_state true" "/usr/bin/python3 -B $H/record.py $PRIV/self_carto_p0/result.npz carto 0 0 0 > record.log 2>&1 &
R=\$!
sleep 4
/usr/bin/python3 -I $H/cpu.py cpu.jsonl cartographer:\$CN > cpu.log 2>&1 &
C=\$!
ros2 bag play $BAG --clock 100 > play.log 2>&1; echo play_rc=\$?
sleep 3
kill -INT \$C; wait \$C
kill -INT \$R; wait \$R; echo record_rc=\$?"
flock -u 8
cat "$OUT/build/outer.log" "$OUT/self_carto_p0/outer.log" "$OUT/self_carto_p0/record.log" | grep -v INFO
