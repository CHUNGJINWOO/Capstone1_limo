#!/usr/bin/env bash
# [노트북 격리 재생] 12-04 맵핑 bag 을 slam_toolbox 에 설정만 바꿔 다시 먹인다. 변형마다 별도 net namespace(바깥 DDS 와 단절).
# 사용: replay.sh <원본 bag 폴더> <새 실행 이름> <변형…>   변형: A(실차 설정) B(odom 을 더 믿음) C(정합·루프 끔=odom 만)
#       D(루프만 끔) E(정합만 끔) F(B + 루프 끔)
set -u
H="$(cd "$(dirname "$0")" && pwd)"; N="$(dirname "$H")"; ROOT="$(cd "$N/../.." && pwd)"
SRC="$(realpath "$1")"; OUT="$N/runs/$2"; shift 2
mkdir "$OUT" || exit 2
exec 8>>/tmp/d5_vnet.lock; flock -w 600 8 || { echo VNET_LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
bash -c "source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 /usr/bin/python3 -B $H/filter_bag.py $SRC $OUT/input" > "$OUT/filter.log" 2>&1 || { echo FILTER_FAIL; cat "$OUT/filter.log"; exit 1; }
BASE="$ROOT/experiments/d28_light_onboard_20261202_L1a0/config/slam_light.yaml"
for V in "$@"; do
  mkdir "$OUT/$V"
  /usr/bin/python3 -I - "$BASE" "$OUT/$V/slam.yaml" "$V" <<'PY'
import sys, yaml
base, out, v = sys.argv[1:4]
y = yaml.safe_load(open(base)); p = y['slam_toolbox']['ros__parameters']
change = {'A': {}, 'B': {'angle_variance_penalty': 0.4, 'minimum_angle_penalty': 0.5, 'distance_variance_penalty': 0.3, 'minimum_distance_penalty': 0.3,
                        'coarse_search_angle_offset': 0.175, 'correlation_search_space_dimension': 0.3},
          'C': {'use_scan_matching': False, 'do_loop_closing': False},
          'D': {'do_loop_closing': False},                                   # 실차 설정에서 루프 닫기만 끔
          'E': {'use_scan_matching': False},                                 # 이웃 스캔 정합 끔, 루프 닫기는 유지
          'F': {'angle_variance_penalty': 0.4, 'minimum_angle_penalty': 0.5, 'distance_variance_penalty': 0.3, 'minimum_distance_penalty': 0.3,
                'coarse_search_angle_offset': 0.175, 'correlation_search_space_dimension': 0.3, 'do_loop_closing': False}}[v]
p.update(change)
yaml.safe_dump(y, open(out, 'w'), sort_keys=False)
print(v, change)
PY
  cat > "$OUT/$V/inner.sh" <<IN
set -u
ip link set lo up && ip link set lo multicast on && mount -t tmpfs tmpfs /dev/shm || exit 3
set +u; source /opt/ros/humble/setup.bash; set -u
export ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR=$OUT/$V/ros_log OMP_NUM_THREADS=2
cd $OUT/$V
ros2 run slam_toolbox async_slam_toolbox_node --ros-args -r __node:=slam_toolbox --params-file $OUT/$V/slam.yaml > slam.log 2>&1 &
/usr/bin/python3 -B $H/watch.py $OUT/$V/result.npz > watch.log 2>&1 &
W=\$!
sleep 5
ros2 bag play $OUT/input --clock 100 > play.log 2>&1
echo play_rc=\$?
sleep 8
kill -INT \$W; wait \$W; echo watch_rc=\$?
IN
  env -i HOME="$OUT/$V" PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 5 timeout ${REPLAY_TIMEOUT:-900} unshare -rnmpfi --mount-proc bash "$OUT/$V/inner.sh" > "$OUT/$V/outer.log" 2>&1 &
done
wait
for V in "$@"; do echo "== $V"; cat "$OUT/$V/outer.log" "$OUT/$V/watch.log"; done
