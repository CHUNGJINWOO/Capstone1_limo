#!/usr/bin/env bash
# [d31 통합] integ2 종단의 사본. 서버만 통합 후보(d31 app), 로봇 쪽 묶음은 integ2 bundle(링크, 읽기만).
# [Claude-06 12-03] 격리 실행(별도 net·mount·pid·ipc namespace, 프로젝트 읽기 전용, 결과 폴더만 쓰기). 사용: run_e2e_select.sh <A|SYM|COR|F|G|U> <실행 이름>
# run_e2e_launch.sh(Claude-04)를 따른다. 공용 시험 락 두 개를 기다려 얻는다.
set -u
SCEN=$1; SEL=$(cd "$(dirname "$0")/.." && pwd); ROOT=$(cd "$SEL/../../.." && pwd); OUT="$SEL/runs/e2e_$2"
mkdir "$OUT" || exit 2
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w ${LOCK_WAIT:-3600} 9 || { echo LOCK_BUSY; echo LOCK_BUSY > "$OUT/rc.txt"; exit 75; }
exec 8>>/tmp/d5_vnet.lock; flock -w ${LOCK_WAIT:-3600} 8 || { echo VNET_LOCK_BUSY; echo VNET_LOCK_BUSY > "$OUT/rc.txt"; exit 75; }
date +%T > "$OUT/start_time.txt"
mkdir "$OUT/snapshot" "$OUT/roslog"; cp "$SEL/tests/mock_world.py" "$SEL/tests/worlds.py" "$SEL/tests/e2e_select.py" "$OUT/snapshot/"
(cd "$SEL" && find -L bundle app tests tools -type f \( -name '*.py' -o -name '*.js' -o -name '*.yaml' -o -name '*.sh' \) ! -path '*__pycache__*' | sort | xargs sha256sum > "$OUT/code.sha256")
env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 19 timeout ${RUN_TIMEOUT:-1200} unshare -rnmpfi --mount-proc bash -c "
  mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
  touch $ROOT/.c06_ro_probe 2>/dev/null && { echo RO_NOT_ENFORCED; exit 3; }
  mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && ip link set lo multicast on
  source /opt/ros/humble/setup.bash && source $ROOT/capstone_ws/install/setup.bash
  export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 HOME=/tmp ROS_LOG_DIR=$OUT/roslog
  export FASTRTPS_DEFAULT_PROFILES_FILE=$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml
  cd /tmp && python3 -s -u $SEL/tests/e2e_select.py $OUT $SCEN > $OUT/e2e.log 2>&1
  rc=\$?; cp -r /tmp/e2e/agent_state $OUT/agent_state 2>/dev/null; echo e2e_rc=\$rc > $OUT/rc.txt
"
rc=$?; [ -f "$OUT/rc.txt" ] || echo "outer_rc=$rc (no result)" > "$OUT/rc.txt"
echo rc=$rc; cat "$OUT/rc.txt"; grep -E '^\[|^SUMMARY|^INFO|Error' "$OUT/e2e.log" | cut -c1-400
