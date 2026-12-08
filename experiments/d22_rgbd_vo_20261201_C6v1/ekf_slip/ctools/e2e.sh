#!/usr/bin/env bash
# [Claude-06] 전체 그래프(tf_audit·ingress·실제 어댑터·ekf_node) 합성 시험: 공용 시험 잠금 안에서 3건씩. 사용: e2e.sh <접두어>
set -u
P="$1"; HERE="$(cd "$(dirname "$0")" && pwd)"
r() { timeout 120 "$HERE/run_scen.sh" "$@" 9>&- 2>&1 | tail -3; }
exec 9> "/tmp/d5-testbench-$(id -u).lock"
flock -w 900 9 || { echo "LOCK_TIMEOUT $(date +%T)"; exit 75; }
echo "LOCK_ACQUIRED c06-ekf $(date +%T)"
r ${P}_basic_full on full --synth basic & r ${P}_basic_adaptive on adaptive --synth basic & r ${P}_basic_off off adaptive --synth basic & wait
r ${P}_slip_full on full --synth slip & r ${P}_slip_adaptive on adaptive --synth slip & r ${P}_nobase_adaptive on adaptive --synth nobase & wait
r ${P}_loss_full on full --synth loss & r ${P}_loss_adaptive on adaptive --synth loss & r ${P}_drop_adaptive on adaptive --synth drop & wait
flock -u 9; echo "E2E_DONE $(date +%T)"
