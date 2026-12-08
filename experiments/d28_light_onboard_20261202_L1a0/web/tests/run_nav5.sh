#!/usr/bin/env bash
# [Claude-04 D28] 격리 실행(별도 network·mount·pid namespace, 프로젝트 읽기 전용, 결과 폴더만 쓰기). 사용: run_e2e_launch.sh <실행 이름>
set -u
WEB=$(cd "$(dirname "$0")/.." && pwd); D28=$(dirname "$WEB"); ROOT=$(cd "$D28/../.." && pwd); OUT="$D28/runs/claude04_$1"
mkdir "$OUT" || exit 2
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w ${LOCK_WAIT:-900} 9 || { echo LOCK_BUSY; exit 75; }
exec 8>>/tmp/d5_vnet.lock; flock -w ${LOCK_WAIT:-900} 8 || { echo VNET_LOCK_BUSY; exit 75; }
date +%T > "$OUT/start_time.txt"
mkdir "$OUT/snapshot" "$OUT/roslog"; cp "$D28/tests/mock_world.py" "$OUT/snapshot/"
(cd "$D28" && sha256sum launch/light_mapping.launch.py config/*.yaml safety/*.py perception/light_depth/*.py localization/icp/*.py localization/ekf_gate/*.py localization/config/*.yaml tests/mock_world.py > "$OUT/stack.sha256")
(cd "$WEB" && find bundle5 fleet_control_v5 v5_parts apply_v5.py tests -type f ! -path '*__pycache__*' | sort | xargs sha256sum > "$OUT/code.sha256")
env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 19 taskset -c 18-23 timeout 1500 unshare -rnmpf --mount-proc bash -c "
  mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
  touch $ROOT/.c04_ro_probe 2>/dev/null && { echo RO_NOT_ENFORCED; exit 3; }
  mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && ip link set lo multicast on
  source /opt/ros/humble/setup.bash && source $ROOT/capstone_ws/install/setup.bash
  export E2E_ICP=${E2E_ICP:-true} E2E_BUNDLE=${E2E_BUNDLE:-bundle5} E2E_NEW=${E2E_NEW:-1} ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 HOME=/tmp ROS_LOG_DIR=$OUT/roslog
  export FASTRTPS_DEFAULT_PROFILES_FILE=$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml
  cd /tmp && python3 -s -u $WEB/tests/e2e_nav5.py $OUT > $OUT/e2e.log 2>&1
  rc=\$?; cp -r /tmp/e2e/agent_state $OUT/agent_state 2>/dev/null; echo e2e_rc=\$rc > $OUT/rc.txt
"
echo rc=$?; cat "$OUT/rc.txt"; grep -E '^\[|^SUMMARY|^INFO|Error' "$OUT/e2e.log" | cut -c1-330
