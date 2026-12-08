#!/usr/bin/env bash
# [Claude-03] run_e2e5.sh 사본(대상: uart_c4 안전·웹). 격리 실행. 프로젝트 읽기 전용, 결과 폴더만 쓰기. 사용: run_e2e2.sh <실행 이름>
set -u
HERE=$(cd "$(dirname "$0")" && pwd); U=$(cd "$HERE/../.." && pwd); D28=$(dirname "$U"); ROOT=$(cd "$D28/../.." && pwd); OUT="$U/mcu_web/runs/$1"
C4="$U/dist/uart_c4"
mkdir "$OUT" || exit 2
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w ${LOCK_WAIT:-600} 9 || { echo LOCK_BUSY; exit 75; }
exec 8>>/tmp/d5_vnet.lock; flock -w ${LOCK_WAIT:-600} 8 || { echo VNET_LOCK_BUSY; exit 75; }
date +%T > "$OUT/start_time.txt"
mkdir "$OUT/snapshot"; cp "$C4"/safety/{light_safety_node.py,safety_core.py,stall_motion.py} "$C4/config/explore_light.yaml" "$OUT/snapshot/"
(cd "$OUT/snapshot" && sha256sum * > ../snapshot.sha256)
(cd "$U" && find dist/uart_c4/web/bundle4/{agent,server} mcu_web/tests -type f ! -path '*__pycache__*' | sort | xargs sha256sum > "$OUT/code.sha256")
WS=$ROOT/capstone_ws/install
env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 19 taskset -c 18-23 timeout 900 unshare -rnmpf --mount-proc bash -c "
  mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
  mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && ip link set lo multicast on
  source /opt/ros/humble/setup.bash && source $WS/limo_msgs/share/limo_msgs/local_setup.bash
  export ROS_DOMAIN_ID=90 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 HOME=/tmp
  cd /tmp && python3 -s -u $HERE/e2e_mcu_web.py $OUT > $OUT/e2e.log 2>&1
  rc=\$?; cp -r /tmp/e2e/agent_state $OUT/agent_state 2>/dev/null; echo e2e_rc=\$rc > $OUT/rc.txt
"
echo rc=$?; cat "$OUT/rc.txt"; grep -E '^\[FAIL|^TIMES|^SUMMARY|Error' "$OUT/e2e.log" | cut -c1-330
