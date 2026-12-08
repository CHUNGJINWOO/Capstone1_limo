#!/usr/bin/env bash
# [12-01] v6h 회귀 묶음: 핵심 단위시험 → Depth·묶음 시험 → 가상망 시험. 격리 환경만(LIMO·모터·호스트 NIC 없음).
# 공용 잠금은 시험마다 잡고 놓는다(다른 에이전트가 사이에 쓸 수 있다). 잠금 때문에 못 시작하면(75) 새 run_id로 다시 시도한다.
# 사용: integ/tests_v6h/run_v6h_regression.sh <새 태그>   (예: v6h_20261201)
set -u
TAG=${1:?태그}; ROOT=$(cd "$(dirname "$0")/../.." && pwd); REPO=$(cd "$ROOT/../.." && pwd)
OUT="$ROOT/integ/logs/$TAG"; L="/tmp/d5-testbench-$(id -u).lock"
mkdir "$OUT" "$OUT/work" || exit 2
cd "$ROOT" || exit 2
say() { echo "$(date +%T) $*" | tee -a "$OUT/summary.txt"; }

# 1) 핵심 단위시험(실행기 안에서 배타 잠금)
rc=75
for k in $(seq 1 20); do
  ( exec 7>>"$L"; flock -w 600 7 ) || continue
  id=${TAG}_core; [ $k = 1 ] || id=${id}_$k
  timeout 600 integ/run_core_tests.sh "$id" > "$OUT/core.log" 2>&1; rc=$?
  [ $rc = 75 ] || break
done
say "core rc=$rc OK=$(grep -c ' OK' integ/logs/$id/summary.txt 2>/dev/null) $(tail -1 integ/logs/$id/summary.txt 2>/dev/null)"

# 2) Depth 시험과 묶음 launch·도구 시험(프로세스 미기동 또는 가짜 ros2, 전용 netns)
G="$ROOT/integ/field/bundle_v6g/edge_real_bundle_v6g"; H="$ROOT/integ/field/bundle_v6h/edge_real_bundle_v6h"
exec 7>>"$L"; flock -w 900 7 || { say "extra NOT_RUN 잠금"; exit 75; }
(
  source /opt/ros/humble/setup.bash; source "$REPO/capstone_ws/install/setup.bash"
  for t in test_depth_map test_field_check test_depth_layer test_floor_calibration test_range_check; do
    timeout 120 python3 -s -B tests/depth/$t.py > "$OUT/$t.log" 2>&1; say "$t rc=$? $(grep -E '^Ran|^OK|^FAILED' "$OUT/$t.log" | tr '\n' ' ')"
  done
  for b in "$G" "$H"; do
    n=$(basename "$b"); mkdir "$OUT/work/$n"
    EDGE_TEST_DIR="$OUT/work/$n" timeout 120 unshare -rn bash -c "ip link set lo up; exec python3 -s -B integ/tests_ros/test_edge_real_launch.py '$b'" > "$OUT/launch_$n.log" 2>&1
    say "launch_$n rc=$? $(grep -E '^Ran|^OK|^FAILED' "$OUT/launch_$n.log" | tr '\n' ' ')"
  done
  EDGE_TEST_DIR="$OUT/work" timeout 300 unshare -rn bash -c "ip link set lo up; exec python3 -s -B integ/tests_v6h/test_bundle_tools.py '$G' '$H'" > "$OUT/bundle_tools.log" 2>&1
  say "bundle_tools rc=$? $(grep -E '^Ran|^OK|^FAILED' "$OUT/bundle_tools.log" | tr '\n' ' ')"
) 7>&-
flock -u 7; exec 7>&-

# 3) 가상망 시험
vnet() {   # vnet <이름> <시나리오> [환경...]
  local name=$1 scen=$2 id rc=75 k; shift 2
  for k in $(seq 1 20); do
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
vnet scancm_fix scancm $FIX D5_EXPECT_LIDAR=1
vnet scancm_neg scancm D5_MOCK_BASE_Z=0.0 D5_MOCK_LASER_Z=-0.034 D5_MOCK_CAMERA_Z=0.19 D5_EXPECT_LIDAR=0
vnet func func $FIX
vnet vsave vsave $FIX
vnet ta ta D5_CLOCK_REPROVE=10 D5_WHEEL_STATIONARY=1 D5_TA_B1=1 D5_REAL_CAMERA=1 D5_RUN_LIMIT_S=900
say DONE
