#!/usr/bin/env bash
# [d31 통합] 서버 하나로 맵핑↔NAV 전환 종단. 격리 실행(별도 network·mount·pid·ipc namespace, 프로젝트 읽기 전용, 결과 폴더만 쓰기, 공용 시험 락). 사용: run_e2e_switch.sh <새 실행 이름>
set -u
C=$(cd "$(dirname "$0")" && pwd); ROOT=$(cd "$C/../../.." && pwd); D28="$ROOT/experiments/d28_light_onboard_20261202_L1a0"; OUT="$C/../runs/switch_$1"; OUT="$(cd "$C/.." && pwd)/runs/switch_$1"
mkdir "$OUT" || exit 2
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w ${LOCK_WAIT:-2400} 9 || { echo LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
exec 8>>/tmp/d5_vnet.lock; flock -w ${LOCK_WAIT:-2400} 8 || { echo VNET_LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
date +%T > "$OUT/start_time.txt"
mkdir "$OUT/snapshot" "$OUT/roslog"; cp "$D28/tests/mock_world.py" "$C/e2e_switch.py" "$OUT/snapshot/"
(cd "$C/.." && find app e2e_switch -type f \( -name '*.py' -o -name '*.sh' -o -name '*.js' \) ! -path '*__pycache__*' 2>/dev/null | sort | xargs sha256sum > "$OUT/code.sha256")
env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 10 timeout ${RUN_TIMEOUT:-1200} unshare -rnmpfi --mount-proc bash -c "
  mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
  touch $ROOT/.c03_ro_probe 2>/dev/null && { echo RO_NOT_ENFORCED; exit 3; }
  mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && ip link set lo multicast on
  source /opt/ros/humble/setup.bash && source $ROOT/capstone_ws/install/setup.bash
  export E2E_ICP=true E2E_NEW=1 ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 HOME=/tmp ROS_LOG_DIR=$OUT/roslog
  export FASTRTPS_DEFAULT_PROFILES_FILE=$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml
  cd /tmp && python3 -s -u $C/e2e_switch.py $OUT > $OUT/e2e.log 2>&1
  rc=\$?; echo e2e_rc=\$rc > $OUT/rc.txt
"
rc=$?; [ -f "$OUT/rc.txt" ] || echo "outer_rc=$rc (no result)" > "$OUT/rc.txt"
cat "$OUT/rc.txt"; grep -E '^\[|^SUMMARY|Error' "$OUT/e2e.log" | cut -c1-330
