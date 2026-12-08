#!/usr/bin/env bash
# [12-01] STALL 후보(v6s1) 가상망 회귀만: 정체 래치(i1_stallwin, 창 끔·켬 × 잡음 없음·실차 정지 잡음) + 기존 기능. 격리 환경만(LIMO·모터·호스트 NIC 없음).
# 공용 잠금은 시험마다 잡고 놓는다(다른 에이전트가 사이에 쓸 수 있다). 잠금 때문에 못 시작하면(75) 새 run_id로 다시 시도한다.
# 사용: integ/tests_stall/run_candidate_vnet.sh <새 태그>
set -u
TAG=${1:?태그}; ROOT=$(cd "$(dirname "$0")/../.." && pwd); REPO=$(cd "$ROOT/../.." && pwd)
OUT="$ROOT/integ/logs/$TAG"; L="/tmp/d5-testbench-$(id -u).lock"
mkdir "$OUT" "$OUT/work" || exit 2
cd "$ROOT" || exit 2
say() { echo "$(date +%T) $*" | tee -a "$OUT/summary.txt"; }

# 3) 가상망 시험
vnet() {   # vnet <이름> <시나리오> [환경...]
  local name=$1 scen=$2 id rc=75 k; shift 2
  for k in $(seq 1 60); do
    ( exec 7>>"$L"; flock -w 900 7 ) || continue
    id=${TAG}_$name; [ $k = 1 ] || id=${id}_$k
    env "$@" timeout 1200 tests/vnet/run_vnet.sh "$id" "$scen" > "$OUT/$id.log" 2>&1; rc=$?
    [ $rc = 75 ] || break
  done
  say "vnet $id scen=$scen rc=$rc $(grep -E 'LEAK_CHECK|RAW_PRESERVE' "$OUT/$id.log" | cut -c1-40 | tr '\n' ' ') PASS=$(grep -c '^\[PASS\]' runs/$id/driver.log 2>/dev/null) FAIL=$(grep -c '^\[FAIL\]' runs/$id/driver.log 2>/dev/null)"
  grep -E '^\[FAIL\]|Traceback' "runs/$id/driver.log" 2>/dev/null | cut -c1-250 | tee -a "$OUT/summary.txt"
  if grep -q 'RAW_PRESERVE=SKIPPED_LOCK' "$OUT/$id.log"; then
    ( exec 8>>"$L"; flock -w 900 8 && nice -n 10 python3 -I -B tests/vnet/preserve_raw.py "runs/$id" \
        "$REPO/local_data/raw_results/d5_vnet_raw/$(basename "$ROOT")" --repo "$REPO" --test-rc "$rc" --keep 2>&1 | tee -a "runs/$id/runner.log" )
    say "preserve_retry $id done=$(grep -c 'RAW_PRESERVE=OK' "runs/$id/runner.log")"
  fi
}
FIX="D5_MOCK_BASE_Z=0.15 D5_MOCK_LASER_Z=-0.034 D5_MOCK_CAMERA_Z=0.04"
ZERO="D5_MOCK_LIDAR_NOISE=$ROOT/fixtures/stall/lidar_zero_noise.csv"                 # 10 Hz, 잡음 0 (시나리오 양성 대조)
NOISE="D5_MOCK_LIDAR_NOISE=$ROOT/fixtures/stall/lidar_static_noise_f5_190834.csv"   # 11-30 실차 정지 기록의 위치 잡음
vnet sw_off_zero i1_stallwin $ZERO
vnet sw_on_zero i1_stallwin $ZERO D5_STALL_WINDOW=0.8
for k in 1 2 3; do
  vnet sw_off_noise$k i1_stallwin $NOISE D5_MOCK_NOISE_START=$((k * 1500))
  vnet sw_on_noise$k i1_stallwin $NOISE D5_MOCK_NOISE_START=$((k * 1500)) D5_STALL_WINDOW=0.8
done
vnet func_off func $FIX
vnet func_on func $FIX D5_STALL_WINDOW=0.8
vnet func_on_noise func $FIX D5_STALL_WINDOW=0.8 $NOISE
vnet vsave_on vsave $FIX D5_STALL_WINDOW=0.8
vnet ta_on ta D5_CLOCK_REPROVE=10 D5_WHEEL_STATIONARY=1 D5_TA_B1=1 D5_REAL_CAMERA=1 D5_RUN_LIMIT_S=900 D5_STALL_WINDOW=0.8
vnet scancm_on scancm $FIX D5_EXPECT_LIDAR=1 D5_STALL_WINDOW=0.8
say DONE
