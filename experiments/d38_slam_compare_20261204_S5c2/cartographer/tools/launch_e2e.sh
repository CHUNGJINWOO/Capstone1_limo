#!/usr/bin/env bash
# [노트북 격리 시험] 실차 launch 프로파일을 녹화 센서(/scan /imu /odom /tf_static)로 시험한다. EKF·Cartographer·(nav)Nav2 는 실제로 띄운다.
# 사용: launch_e2e.sh <원본 bag 폴더> <새 실행 이름> map_only|nav   (CARTO_LUA=<lua 이름> 으로 설정 선택)
# 확인: 중복 SLAM 점검의 PASS/FAIL/UNCERTAIN, /map·map->odom, 저장 스크립트, (nav) Nav2 활성·global costmap 장애물 칸·/cmd_vel 발행자.
# 학습 메모: 배포 묶음은 scratch 사본(LIGHT_COPY)을 쓴다. 로봇이 명령을 따르지 않는 재생이므로 주행·탐색 성능은 알 수 없다.
set -u
H="$(cd "$(dirname "$0")" && pwd)"; C="$(dirname "$H")"; ROOT="$(cd "$C/../../.." && pwd)"
SRC="$(realpath "$1")"; NAME="$2"; PROFILE="$3"
OUT="$C/runs/$NAME"; PRIV="$ROOT/local_data/d38_slam_1204/cartographer/$NAME"
LIGHT_COPY=${LIGHT_COPY:?묶음 사본 경로}
[ ! -e "$OUT" ] && [ ! -e "$PRIV" ] || { echo "이미 있는 실행 이름" >&2; exit 2; }
mkdir -p "$OUT" "$PRIV"
exec 8>>/tmp/d5_vnet.lock; flock -w 3600 8 || { echo VNET_LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
date -Is > "$OUT/lock_acquired.txt"
bash -c "source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 /usr/bin/python3 -B $H/filter_bag.py $SRC $PRIV/input launch" > "$OUT/filter.log" 2>&1 || { echo FILTER_FAIL; cat "$OUT/filter.log"; exit 1; }
EXTRA="use_sim_time:=true start_sensors:=false publish_base_tf:=false"
[ "$PROFILE" = nav ] && EXTRA="$EXTRA camera:=false icp:=false"
[ -n "${CARTO_LUA:-}" ] && EXTRA="$EXTRA carto_lua:=$CARTO_LUA"
echo "launch args: $EXTRA" > "$OUT/args.txt"
cat > "$OUT/inner.sh" <<IN
set -u
ip link set lo up && ip link set lo multicast on && mount -t tmpfs tmpfs /dev/shm || exit 3
set +u; source /opt/ros/humble/setup.bash; set -u
export ROS_DOMAIN_ID=98 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR=$OUT/ros_log OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
cd $OUT
CHK="/usr/bin/python3 -B $C/field/check_single_slam.py"
slam_start() { setsid env --default-signal=INT,TERM ros2 run slam_toolbox async_slam_toolbox_node --ros-args -r __node:=slam_toolbox --params-file $LIGHT_COPY/config/slam_light.yaml -p use_sim_time:=true -p scan_topic:=/scan > \$1 2>&1 & S=\$!; }
slam_stop() { kill -INT -- -\$S; wait \$S 2>/dev/null; sleep 3; }
CHECK_S=6 \$CHK pre > check_0_nosensor.txt 2>&1; echo "pre_no_sensor rc=\$? (기대 2)"
ros2 bag play $PRIV/input --clock 100 > play.log 2>&1 &
BP=\$!
sleep 8
\$CHK pre > check_1_pre.txt 2>&1; echo "pre_clean rc=\$? (기대 0)"
slam_start slam_neg1.log; sleep 12
\$CHK pre > check_2_pre_slam.txt 2>&1; echo "pre_with_slam_toolbox rc=\$? (기대 1)"
slam_stop
setsid env --default-signal=INT,TERM ros2 launch $C/launch/cartographer_light.launch.py light_root:=$LIGHT_COPY profile:=$PROFILE save_state:=$PRIV/final.pbstream $EXTRA > launch.log 2>&1 &
L=\$!
sleep 50
\$CHK run > check_3_run.txt 2>&1; echo "run rc=\$? (기대 0)"
ros2 node list --no-daemon --spin-time 5 > nodes.txt 2>&1
for t in /map /tf /cmd_vel /cmd_vel_locked /scan_slam; do echo "== \$t"; ros2 topic info -v \$t --no-daemon --spin-time 4 2>&1 | grep -E 'Publisher count|Node name|Endpoint type|Unknown'; done > topics.txt
if [ $PROFILE = nav ]; then
  timeout 90 /usr/bin/python3 -B $LIGHT_COPY/deploy/nav2_bringup_check.py 60 > nav2_check.txt 2>&1; echo "nav2_bringup rc=\$? (기대 0)"
  timeout 40 /usr/bin/python3 -B $H/costmap_probe.py > costmap.txt 2>&1; echo "costmap rc=\$? (기대 0)"
  echo "launch.log TF 외삽/대기 오류 수: \$(grep -c -i -E 'extrapolation|Timed out waiting for transform|Transform data too old' launch.log)"
fi
CARTO_USE_SIM_TIME=false bash $C/field/save_carto_map.sh $PRIV/saved > save.log 2>&1; echo "save rc=\$? (기대 0)"
slam_start slam_neg2.log; sleep 12
\$CHK run > check_4_run_slam.txt 2>&1; echo "run_with_slam_toolbox rc=\$? (기대 1)"
slam_stop
kill -INT -- -\$L; wait \$L; echo "launch_rc=\$?"
ls -l $PRIV/final.pbstream
kill -INT \$BP; wait \$BP 2>/dev/null
true
IN
env -i HOME="$PRIV" PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 5 timeout 420 unshare -rnmpfi --mount-proc bash "$OUT/inner.sh" > "$OUT/outer.log" 2>&1
echo "outer_rc=$?" >> "$OUT/outer.log"
date -Is > "$OUT/lock_released.txt"; flock -u 8
cat "$OUT/outer.log"; for f in "$OUT"/check_*.txt "$OUT"/costmap.txt "$OUT"/save.log; do [ -f "$f" ] && { echo "== $(basename "$f")"; cat "$f"; }; done
