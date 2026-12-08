#!/bin/bash
# Runs the auto-recover variant launch N times in sequence (tags v1..vN). usage: chain_variant.sh [N]
HERE=$(cd "$(dirname "$0")" && pwd); EXP=$(dirname "$HERE"); N=${1:-3}
for i in $(seq 1 $N); do
  LAUNCH_FILE=$EXP/launch/sim_diff_autorecover.launch.py FAILSAFE_HOLD=120 bash $HERE/run_final.sh v$i 1200 > $EXP/runs_v$i.driver.out 2>&1
  sleep 5
done
echo done > $EXP/chain_variant.done
