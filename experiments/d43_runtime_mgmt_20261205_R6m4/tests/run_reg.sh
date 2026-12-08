#!/usr/bin/env bash
# [d43 후보 2] d31 의 run_full.sh 를 본뜬 부분 회귀: base = d31 통합본, cand = d31 통합본 + readiness.py 후보 하나만 교체. 원본은 읽기 전용.
# 사용: run_reg.sh <새 실행 이름>
set -u
E="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$E/../.." && pwd)"; N="$ROOT/experiments/d31_final_integration_20261204_F1n0"; OUT="$E/runs/$1"
TESTS=${TESTS:-"test_gate_reset_server.py test_gate_reset_worker.py test_manual_watchdog_predicate_fix_20261120.py test_motion_watchdog.py test_phase12_watchdog_gid_independent_20261120.py test_phase45_independent_20261121.py test_phase4_readiness.py test_phase4_supervisor.py test_phase5_guide.py test_r2_watchdog_shutdown_20261123.py test_r1_4_safety_contract_hardening_20261123.py test_phase45_fix_20261121.py test_r8_supervisor_sim.py test_gate_boot_reconcile.py test_phase20_agent_sigkill.py test_unified_server.py test_guide_onboard.py test_visitor_gateway.py"}
I="$ROOT/experiments/d29_autoloc_20261203_C6a1/integ2_1204"
mkdir "$OUT" || exit 2
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w ${LOCK_WAIT:-600} 9 || { echo LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
exec 8>>/tmp/d5_vnet.lock; flock -w ${LOCK_WAIT:-600} 8 || { echo VNET_LOCK_BUSY | tee "$OUT/rc.txt"; exit 75; }
(cd "$E" && sha256sum cand2/server/fleet_server/readiness.py) > "$OUT/code.sha256"
cat > "$OUT/inner.sh" <<IN
set -u
mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
touch $ROOT/.c03_ro_probe 2>/dev/null && { echo RO_NOT_ENFORCED; exit 3; }
mount -t tmpfs tmpfs /tmp && mount -t tmpfs tmpfs /dev/shm && ip link set lo up && ip link set lo multicast on
set +u; source /opt/ros/humble/setup.bash; source $ROOT/capstone_ws/install/setup.bash; set -u
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 HOME=/tmp PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
BASEPP=\$PYTHONPATH
for V in ${VARIANTS:-base cand}; do
  APP=$N/app/fleet_control
  R=/tmp/\$V; mkdir -p \$R/fleet_control $OUT/\$V
  (cd $ROOT/fleet_control && tar --exclude=./secrets --exclude=./data --exclude=__pycache__ -cf - .) | tar -xf - -C \$R/fleet_control
  for d in server agent scripts tools rmf_adapter; do [ -d \$APP/\$d ] && { rm -rf \$R/fleet_control/\$d; cp -r \$APP/\$d \$R/fleet_control/\$d; }; done
  cp \$APP/tests/*.py \$R/fleet_control/tests/
  if [ \$V = cand ]; then cp $E/cand2/server/fleet_server/readiness.py \$R/fleet_control/server/fleet_server/readiness.py; fi
  if true; then cp $I/tests/test_recovery_check.py $I/tests/test_agent_guard.py $I/tests/test_integ2.py $I/tests/test_initial_pose_adapted.py $I/tests/test_panel_logic.js \$R/fleet_control/tests/; fi
  ln -s $ROOT/experiments \$R/experiments; ln -s $ROOT/capstone_ws \$R/capstone_ws; ln -s $ROOT/docs \$R/docs; ln -s $ROOT/local-only \$R/local-only
  export CAPSTONE45_SNAPSHOT=\$R CAPSTONE_INTEG2=$I
  export PYTHONPATH=\$R/fleet_control/server:\$R/fleet_control/agent/limo_robot_agent:\$R/fleet_control/tools:\$R/fleet_control/tests:\$BASEPP
  cd \$R/fleet_control/tests
  for t in ${TESTS:-test_*.py}; do
    rm -rf /dev/shm/*
    timeout -k 5 150 /usr/bin/python3 -B -m pytest -q -p no:cacheprovider \$t > $OUT/\$V/\$t.log 2>&1; rc=\$?
    echo "\$t rc=\$rc \$(tail -1 $OUT/\$V/\$t.log | cut -c1-160)" >> $OUT/\$V.summary.txt
  done
  for t in ${NODE_TESTS-}; do [ -f \$t ] || continue
    timeout -k 5 100 node \$t > $OUT/\$V/\$t.log 2>&1; echo "\$t rc=\$? \$(tail -1 $OUT/\$V/\$t.log | cut -c1-160)" >> $OUT/\$V.summary.txt
  done
  cd /tmp
done
IN
NODEDIR=$(dirname "$(command -v node)")   # 학습 메모: /usr/bin/node 는 v12 라 ?? 문법을 모른다. 로그인 셸의 node 를 쓴다
env -i HOME=/tmp PATH="$NODEDIR:/usr/bin:/bin" LANG=C.UTF-8 nice -n 15 timeout 5400 unshare -rnmpfi --mount-proc bash "$OUT/inner.sh" > "$OUT/outer.log" 2>&1
echo rc=$? | tee "$OUT/rc.txt"
for V in ${VARIANTS:-base cand}; do echo "$V files=$(wc -l < "$OUT/$V.summary.txt") nonzero=$(grep -vc ' rc=0 ' "$OUT/$V.summary.txt")"; done
