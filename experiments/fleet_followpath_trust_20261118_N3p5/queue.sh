#!/bin/bash
# sequential queue of isolated Gazebo runs (one at a time); each line: run_id domain script [scenario]
cd "$(dirname "$0")"
while read -r id dom script scen; do
  [ -z "$id" ] && continue
  if [ -n "$scen" ]; then SIM_EXTRA="--scenario $scen" ./run_isolated.sh "$id" "$dom" "$script" > "$id.console" 2>&1 < /dev/null
  else ./run_isolated.sh "$id" "$dom" "$script" > "$id.console" 2>&1 < /dev/null; fi
  while pgrep -f -- "--run-id $id " > /dev/null; do sleep 3; done
  echo "$id done $(date +%T)" >> queue.log
done
