#!/usr/bin/env bash
# [d31 통합] Codex 의 RMF↔Mission Manager 시험(합성 Agent)을 통합 서버에 실행. 시험 파일은 Codex 원본의 사본(원본 증거를 덮어쓰지 않게).
# 실차·Gazebo 아님. 격리 namespace + 공용 시험 락. 사용: run_rmf.sh <새 실행 이름>
set -u
H=$(cd "$(dirname "$0")" && pwd); N=$(dirname "$H"); ROOT=$(cd "$N/../.." && pwd); OUT="$N/runs/rmf_$1"
mkdir "$OUT" || exit 2
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w ${LOCK_WAIT:-7200} 9 || { echo LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
exec 8>>/tmp/d5_vnet.lock; flock -w ${LOCK_WAIT:-7200} 8 || { echo VNET_LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
mkdir "$OUT/work" "$OUT/work/evidence" "$OUT/roslog"
cp "$H"/fixture.py "$H"/test_bundle5.py "$H"/run_rmf_smoke.py "$OUT/work/"
mkdir "$OUT/work/candidate"; ln -s "$N/app/fleet_control/rmf_adapter" "$OUT/work/candidate/rmf_adapter"
(cd "$N" && find -H app/fleet_control/server app/fleet_control/rmf_adapter rmf_test -type f ! -path '*__pycache__*' | sort | xargs sha256sum) > "$OUT/code.sha256"
env -i HOME=$HOME PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 10 timeout 600 unshare -rnmpfi --mount-proc bash -c "
  mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
  touch $ROOT/.c03_ro_probe 2>/dev/null && { echo RO_NOT_ENFORCED; exit 3; }
  mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && ip link set lo multicast on
  source /opt/ros/humble/setup.bash && source \$HOME/rmf_isolated/env.sh && source $ROOT/capstone_ws/install/setup.bash
  export ROS_DOMAIN_ID=204 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1 HOME_RO=\$HOME ROS_LOG_DIR=$OUT/roslog
  export FASTRTPS_DEFAULT_PROFILES_FILE=$ROOT/experiments/d15_field_run_20261130_H1m7/candidate/central/fastdds_loopback.xml
  export PYTHONPATH=$N/app/fleet_control/server:$N/app/fleet_control/rmf_adapter:$N/app/fleet_control/rmf_adapter/tests:$OUT/work:\$PYTHONPATH
  cd $OUT/work || exit 3
  VISITOR_CANDIDATE=1 FENCED_CANDIDATE=1 timeout 200 /usr/bin/python3 -B -m unittest -v test_bundle5 > $OUT/test_bundle5.log 2>&1; echo unit_rc=\$? > $OUT/rc.txt
  timeout 300 /usr/bin/python3 -B run_rmf_smoke.py > $OUT/rmf_core_smoke.log 2>&1; echo smoke_rc=\$? >> $OUT/rc.txt
"
cat "$OUT/rc.txt"; tail -n 4 "$OUT/test_bundle5.log"; grep -E '^PASS|Error|assert' "$OUT/rmf_core_smoke.log" | cut -c1-250
