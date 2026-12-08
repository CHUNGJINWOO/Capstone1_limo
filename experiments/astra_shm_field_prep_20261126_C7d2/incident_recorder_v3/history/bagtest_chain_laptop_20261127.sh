#!/usr/bin/env bash
set -o pipefail
source /home/USER_NAME/school/2026-2/Capstone1_limo/experiments/astra_shm_field_prep_20261126_C7d2/ab_tools/owned_processes.sh
W=/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/astra_shm_field_prep_20261126_C7d2/tools/run_profile.sh; XML=/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/astra_shm_field_prep_20261126_C7d2/config/fastdds_shm_large.xml
owned_start bag INT "$W" shm "$XML" timeout --preserve-status -s INT 6 ros2 bag record -o d1 /scratch_bt > d1.log 2>&1 || exit 37; MP=$OWNED_LAST_PID
echo MP=$MP; s=$(date +%s.%N); while kill -0 "$MP" 2>/dev/null; do read -t 0.5 <> <(:); [ $(( $(date +%s) - ${s%.*} )) -gt 25 ] && break; done
wait "$MP"; echo measure_exit=$? elapsed=$(echo "$(date +%s.%N) - $s" | bc)
owned_cleanup cleanup.log 50; echo cleanup=$?; cat cleanup.log
