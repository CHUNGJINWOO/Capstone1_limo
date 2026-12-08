#!/usr/bin/env bash
# [Claude-04 D28 v2] 격리 실행. 프로젝트 읽기 전용, 결과 폴더만 쓰기. 사용: run_e2e2.sh <실행 이름>
set -u
WEB=$(cd "$(dirname "$0")/.." && pwd); D28=$(dirname "$WEB"); ROOT=$(cd "$D28/../.." && pwd); OUT="$D28/runs/claude04_$1"
mkdir "$OUT" || exit 2
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w ${LOCK_WAIT:-600} 9 || { echo LOCK_BUSY; exit 75; }
exec 8>>/tmp/d5_vnet.lock; flock -w ${LOCK_WAIT:-600} 8 || { echo VNET_LOCK_BUSY; exit 75; }
date +%T > "$OUT/start_time.txt"
mkdir "$OUT/snapshot"; cp "$D28"/safety/{light_safety_node.py,safety_core.py,stall_motion.py} "$D28/config/explore_light.yaml" "$OUT/snapshot/"
(cd "$OUT/snapshot" && sha256sum * > ../snapshot.sha256)
(cd "$WEB" && find fleet_control_v5 apply_v5.py v5_parts tests -type f ! -path '*__pycache__*' | sort | xargs sha256sum > "$OUT/code.sha256")
WS=$ROOT/capstone_ws/install
env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 19 taskset -c 18-23 timeout 900 unshare -rnmpf --mount-proc bash -c "
  mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
  mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && ip link set lo multicast on
  source /opt/ros/humble/setup.bash && source $WS/limo_msgs/share/limo_msgs/local_setup.bash
  export ROS_DOMAIN_ID=90 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 HOME=/tmp
  cd /tmp && python3 -s -u $WEB/tests/e2e_onboard5.py $OUT > $OUT/e2e.log 2>&1
  rc=\$?; cp -r /tmp/e2e/agent_state $OUT/agent_state 2>/dev/null; echo e2e_rc=\$rc > $OUT/rc.txt
"
echo rc=$?; cat "$OUT/rc.txt"; grep -E '^\[FAIL|^TIMES|^SUMMARY|Error' "$OUT/e2e.log" | cut -c1-330
