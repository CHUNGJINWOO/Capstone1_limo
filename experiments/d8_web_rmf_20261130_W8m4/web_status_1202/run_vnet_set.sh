#!/usr/bin/env bash
# [Claude-04] 웹 수정본 격리 가상망 확인(실차·모터·호스트 NIC 없음). 시험마다 공용 잠금(runner 안)을 잡고 놓는다.
# 사용: run_vnet_set.sh <태그> <시작 시각 HH:MM>
set -u
TAG=${1:?태그}; AT=${2:?HH:MM}; HERE=$(cd "$(dirname "$0")" && pwd); ROOT="$HERE/vrun_ws1202"; OUT="$HERE/vnet_logs/$TAG"
mkdir -p "$HERE/vnet_logs" && mkdir "$OUT" || exit 2; cd "$ROOT" || exit 2
say() { echo "$(date +%T) $*" | tee -a "$OUT/summary.txt"; }
while [ "$(date +%s)" -lt "$(date -d "$AT" +%s)" ]; do sleep 20; done
say "START"
FIX="D5_MOCK_BASE_Z=0.15 D5_MOCK_LASER_Z=-0.034 D5_MOCK_CAMERA_Z=0.04"; W="D5_STALL_WINDOW=0.8"
vnet() {
  local name=$1 scen=$2 id rc=75 k; shift 2
  for k in $(seq 1 30); do
    ( exec 7>>"/tmp/d5-testbench-$(id -u).lock"; flock -w 600 7 ) || continue
    id=${TAG}_$name; [ $k = 1 ] || id=${id}_$k
    env "$@" timeout 1200 tests/vnet/run_vnet.sh "$id" "$scen" > "$OUT/$id.log" 2>&1; rc=$?
    [ $rc = 75 ] || break; sleep 5
  done
  say "vnet $id scen=$scen rc=$rc $(grep -E 'LEAK_CHECK|RAW_PRESERVE' "$OUT/$id.log" | cut -c1-40 | tr '\n' ' ') PASS=$(grep -c '^\[PASS\]' runs/$id/driver.log 2>/dev/null) FAIL=$(grep -c '^\[FAIL\]' runs/$id/driver.log 2>/dev/null)"
  grep -E '^\[FAIL\]|Traceback' "runs/$id/driver.log" 2>/dev/null | cut -c1-250 | tee -a "$OUT/summary.txt"
}
shift 2
if [ $# -gt 0 ]; then for item in "$@"; do IFS=: read -r n s e <<< "$item"; vnet "$n" "$s" $FIX $W $e; done; else
  vnet contract i1_contract $FIX $W
  vnet vsave vsave $FIX $W
  vnet ta ta D5_CLOCK_REPROVE=10 D5_WHEEL_STATIONARY=1 D5_TA_B1=1 D5_REAL_CAMERA=1 D5_RUN_LIMIT_S=900 $W
  vnet tablip ta_blip D5_CLOCK_REPROVE=10 D5_WHEEL_STATIONARY=1 D5_REAL_CAMERA=1 D5_RUN_LIMIT_S=600 $W
  vnet replay replay D5_SEC=1 $FIX $W
  vnet delayed delayed D5_SEC=1 $FIX $W
fi
say DONE
