#!/usr/bin/env bash
# [Claude-04] 합성 9건만 다시 실행(공용 잠금 안, 3개씩 병렬). 사용: synth.sh <접두어>
set -u
P="$1"; HERE="$(cd "$(dirname "$0")" && pwd)"
r() { timeout 120 "$HERE/run_scen.sh" "$@" 9>&- 2>&1 | tail -3; }
exec 9> "/tmp/d5-testbench-$(id -u).lock"
flock -w 600 9 || { echo LOCK_TIMEOUT; exit 75; }
[ "$(date +%H%M)" -lt 1536 ] || { echo "NO_TIME $(date +%T)"; exit 76; }
echo "LOCK_ACQUIRED synth $(date +%T)"
r ${P}_basic_off off full --synth basic & r ${P}_basic_full on full --synth basic & r ${P}_basic_icp on icp --synth basic & wait
r ${P}_slip_full on full --synth slip & r ${P}_loss_full on full --synth loss & r ${P}_drop_full on full --synth drop & wait
r ${P}_nobase_full on full --synth nobase & r ${P}_death_full on full --synth ekfdeath & r ${P}_loss_off off full --synth loss & wait
flock -u 9; echo "SYNTH_DONE $(date +%T)"
