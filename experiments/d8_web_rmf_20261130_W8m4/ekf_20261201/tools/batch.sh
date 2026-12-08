#!/usr/bin/env bash
# [Claude-04] 공용 시험 잠금 안에서만 실행: ① 합성 9건(3개씩 병렬) ② 가상망 func(ekf 켬) ③ 실차 bag 3건(병렬, 15:38:30까지로 길이 제한).
# 잠금은 단계 사이에 돌려준다. 다른 세션의 실행을 건드리지 않고 flock -w로 기다린다. 사용: batch.sh <접두어>
set -u
P="$1"; HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$HERE/.."; REPO="$(cd "$ROOT/../../.." && pwd)"; L="$REPO/local_data"
LOCK="/tmp/d5-testbench-$(id -u).lock"
left() { echo $(( $(date -d 15:38:30 +%s) - $(date +%s) )); }
r() { timeout 460 "$HERE/run_scen.sh" "$@" 9>&- 2>&1 | tail -3; }
[ "$(left)" -gt 240 ] || { echo "NO_TIME"; exit 76; }
exec 9> "$LOCK"; flock -w $(( $(left) - 200 )) 9 || { echo "LOCK_TIMEOUT synth"; exit 75; }
echo "LOCK_ACQUIRED synth $(date +%T)"
r ${P}_basic_off off full --synth basic & r ${P}_basic_full on full --synth basic & r ${P}_basic_icp on icp --synth basic & wait
r ${P}_slip_full on full --synth slip & r ${P}_loss_full on full --synth loss & r ${P}_drop_full on full --synth drop & wait
r ${P}_nobase_full on full --synth nobase & r ${P}_death_full on full --synth ekfdeath & r ${P}_loss_off off full --synth loss & wait
flock -u 9; echo "SYNTH_DONE $(date +%T)"
if [ "$(left)" -gt 100 ]; then
  D5_LOCK_WAIT=$(( $(left) - 90 )) D5_EKF=1 D5_MOCK_IMU=1 D5_RUN_LIMIT_S=150 timeout 300 bash "$ROOT/vrun/tests/vnet/run_vnet.sh" "${P}_func_ekf" func > "$ROOT/runs/${P}_func_ekf.console" 2>&1 9>&-
  echo "VNET_DONE rc=$? $(date +%T)"; grep -E "D5_VNET|LEAK_CHECK|RAW_PRESERVE|^\[FAIL\]|시작하지 않음" "$ROOT/runs/${P}_func_ekf.console" | cut -c1-300
else echo "VNET_SKIPPED_NO_TIME"; fi
if [ "$(left)" -gt 90 ] && flock -w $(( $(left) - 80 )) 9; then
  D=$(( $(left) - 20 )); [ "$D" -le 310 ] || D=310
  echo "LOCK_ACQUIRED bag $(date +%T) dur=$D"
  r ${P}_bag_run010 on full --bag "$L/robot_originals_20261122/limo-real-auto-mapping__20261113_run_010/bag" --dur "$D" &
  r ${P}_bag_resumed on full --bag "$L/raw_results/limo_runs/20261119_auto_map_resumed/rosbag" --dur "$(( D < 140 ? D : 140 ))" &
  r ${P}_bag_full03 on full --bag "$L/raw_results/limo_runs/20261119_auto_map_full_03/rosbag" --dur "$(( D < 180 ? D : 180 ))" &
  wait; flock -u 9; echo "BAG_DONE $(date +%T)"
else echo "BAG_SKIPPED_NO_TIME_OR_LOCK"; fi
echo "BATCH_END $(date +%T)"
