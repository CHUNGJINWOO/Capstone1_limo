#!/usr/bin/env bash
# [Claude-04] edge_gate_core 사본 빌드·시험. 설치·시스템 변경 없음, 공용 잠금, nice·2코어, 격리 namespace. 사용: run_gate.sh <새 태그>
set -u
TAG=${1:?태그}; HERE=$(cd "$(dirname "$0")" && pwd); OUT="$HERE/runs/$TAG"; mkdir -p "$HERE/runs" && mkdir "$OUT" || exit 2
DEPLOY=/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/d5_edge_close_20261129_K2c8/install_b2/limo_dist_edge/lib/libedge_gate_core.a
if [ "${INNER:-0}" != 1 ]; then
  exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w ${LOCK_WAIT:-2400} 9 || { echo LOCK_BUSY; exit 75; }
  date +%T > "$OUT/start_time.txt"
  env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 INNER=1 nice -n 19 taskset -c 0-1 timeout 1500 unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && exec '$HERE/run_gate.sh.inner' '$HERE' '$OUT' '$DEPLOY'" 9>&-
  exit $?
fi
