#!/usr/bin/env bash
# [Claude-06 12-04] 전체 서버·Agent 회귀: 저장소 fleet_control/tests 의 모든 test_*.py(pytest, 파일별)와 test_*.cjs/js 를
# 같은 격리(별도 net·mount·pid·ipc namespace, 프로젝트 읽기 전용, secrets·data 제외 사본)에서 d30 원본(base)과 통합 후보(cand)에 각각 실행한다.
# 사용: run_full.sh <새 실행 이름>
set -u
N="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$N/../../.." && pwd)"; OUT="$N/runs/$1"
mkdir "$OUT" || exit 2
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w ${LOCK_WAIT:-1800} 9 || { echo LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
exec 8>>/tmp/d5_vnet.lock; flock -w ${LOCK_WAIT:-1800} 8 || { echo VNET_LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
cat > "$OUT/inner.sh" <<IN
set -u
mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
touch $ROOT/.c06_ro_probe 2>/dev/null && { echo RO_NOT_ENFORCED; exit 3; }
mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && ip link set lo multicast on
set +u; source /opt/ros/humble/setup.bash; source $ROOT/capstone_ws/install/setup.bash; set -u
export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 HOME=/tmp PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
BASEPP=\$PYTHONPATH
for V in base cand; do
  if [ \$V = base ]; then APP=$ROOT/experiments/d30_web_visitor_20261204_W1a0/app/fleet_control; else APP=$N/app/fleet_control; fi
  R=/tmp/\$V; mkdir -p \$R/fleet_control $OUT/\$V
  (cd $ROOT/fleet_control && tar --exclude=./secrets --exclude=./data --exclude=__pycache__ -cf - .) | tar -xf - -C \$R/fleet_control
  for d in server agent scripts tools; do [ -d \$APP/\$d ] && { rm -rf \$R/fleet_control/\$d; cp -r \$APP/\$d \$R/fleet_control/\$d; }; done
  cp \$APP/tests/* \$R/fleet_control/tests/
  ln -s $ROOT/experiments \$R/experiments; ln -s $ROOT/capstone_ws \$R/capstone_ws; ln -s $ROOT/docs \$R/docs
  export CAPSTONE45_SNAPSHOT=\$R
  export PYTHONPATH=\$R/fleet_control/server:\$R/fleet_control/agent/limo_robot_agent:\$R/fleet_control/tools:\$R/fleet_control/tests:\$BASEPP
  cd \$R/fleet_control/tests
  for t in test_*.py; do
    rm -rf /dev/shm/*
    timeout -k 5 150 /usr/bin/python3 -B -m pytest -q -p no:cacheprovider \$t > $OUT/\$V/\$t.log 2>&1; rc=\$?
    echo "\$t rc=\$rc \$(tail -1 $OUT/\$V/\$t.log | cut -c1-160)" >> $OUT/\$V.summary.txt
  done
  for t in test_*.cjs test_*.js; do [ -f \$t ] || continue
    timeout -k 5 100 node \$t > $OUT/\$V/\$t.log 2>&1; echo "\$t rc=\$? \$(tail -1 $OUT/\$V/\$t.log | cut -c1-160)" >> $OUT/\$V.summary.txt
  done
  cd /tmp
done
IN
env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 15 timeout 3500 unshare -rnmpfi --mount-proc bash "$OUT/inner.sh" > "$OUT/outer.log" 2>&1
echo rc=$? | tee "$OUT/rc.txt"
