#!/usr/bin/env bash
# [12-01] 통합 후보(v87 Central + v6s1 Edge 코드, STALL 0.8 s 창 켬) 회귀: 핵심 → 가상망(창 켬) → rosbag 기록 → Depth·launch·묶음.
# 격리 환경만(LIMO·모터·호스트 NIC 없음). 공용 잠금은 시험마다 잡고 놓는다. 사용: run_v7_regression.sh <새 태그>
set -u
TAG=${1:?태그}; ROOT=$(cd "$(dirname "$0")/../.." && pwd); REPO=$(cd "$ROOT/../.." && pwd)
OUT="$ROOT/integ/logs/$TAG"; L="/tmp/d5-testbench-$(id -u).lock"; mkdir "$OUT" "$OUT/work" || exit 2; cd "$ROOT" || exit 2
say() { echo "$(date +%T) $*" | tee -a "$OUT/summary.txt"; }
vnet() {   # vnet <이름> <시나리오> [환경...]
  local name=$1 scen=$2 id rc=75 k; shift 2
  for k in $(seq 1 80); do
    ( exec 7>>"$L"; flock -w 900 7 ) || continue
    id=${TAG}_$name; [ $k = 1 ] || id=${id}_$k
    env "$@" timeout 1200 tests/vnet/run_vnet.sh "$id" "$scen" > "$OUT/$id.log" 2>&1; rc=$?
    [ $rc = 75 ] || break; sleep 3
  done
  say "vnet $id scen=$scen rc=$rc $(grep -E 'LEAK_CHECK|RAW_PRESERVE' "$OUT/$id.log" | cut -c1-40 | tr '\n' ' ') PASS=$(grep -c '^\[PASS\]' runs/$id/driver.log 2>/dev/null) FAIL=$(grep -c '^\[FAIL\]' runs/$id/driver.log 2>/dev/null)"
  grep -E '^\[FAIL\]|Traceback' "runs/$id/driver.log" 2>/dev/null | cut -c1-250 | tee -a "$OUT/summary.txt"
  if grep -q 'RAW_PRESERVE=SKIPPED_LOCK' "$OUT/$id.log"; then
    ( exec 8>>"$L"; flock -w 900 8 && nice -n 10 python3 -I -B tests/vnet/preserve_raw.py "runs/$id" \
        "$REPO/local_data/raw_results/d5_vnet_raw/$(basename "$ROOT")" --repo "$REPO" --test-rc "$rc" --keep 2>&1 | tee -a "runs/$id/runner.log" | tail -1 )
  fi
}
rc=75
for k in $(seq 1 60); do
  ( exec 7>>"$L"; flock -w 900 7 ) || continue
  id=${TAG}_core; [ $k = 1 ] || id=${id}_$k
  timeout 600 integ/run_core_tests.sh "$id" > "$OUT/core.log" 2>&1; rc=$?
  [ $rc = 75 ] || break; sleep 3
done
say "core rc=$rc OK=$(grep -c ' OK' integ/logs/$id/summary.txt 2>/dev/null) $(tail -1 integ/logs/$id/summary.txt 2>/dev/null)"
FIX="D5_MOCK_BASE_Z=0.15 D5_MOCK_LASER_Z=-0.034 D5_MOCK_CAMERA_Z=0.04"
W="D5_STALL_WINDOW=0.8"
NOISE="D5_MOCK_LIDAR_NOISE=$ROOT/fixtures/stall/lidar_static_noise_f5_190834.csv"
ZERO="D5_MOCK_LIDAR_NOISE=$ROOT/fixtures/stall/lidar_zero_noise.csv"
vnet func func $FIX $W
vnet vsave vsave $FIX $W
vnet ta ta D5_CLOCK_REPROVE=10 D5_WHEEL_STATIONARY=1 D5_TA_B1=1 D5_REAL_CAMERA=1 D5_RUN_LIMIT_S=900 $W
vnet stall_zero i1_stallwin $ZERO D5_STALLWIN_RESET=1 D5_SEC=1 $W
vnet stall_noise i1_stallwin $NOISE D5_MOCK_NOISE_START=1500 D5_STALLWIN_RESET=1 D5_SEC=1 $W
vnet func_noise func $FIX $W $NOISE
vnet scancm_fix scancm $FIX D5_EXPECT_LIDAR=1 $W
vnet scancm_neg scancm D5_MOCK_BASE_Z=0.0 D5_MOCK_LASER_Z=-0.034 D5_MOCK_CAMERA_Z=0.19 D5_EXPECT_LIDAR=0 $W
vnet depthcm_on depthreal D5_SHM=1 D5_REAL_CAMERA=1 D5_DEPTH_OBSTACLES=1 $W
# rosbag: 실제 Central 그래프에 현장 기록 도구를 붙여 기록(구독만).
for k in $(seq 1 20); do
  id=${TAG}_rec_$k
  env $W timeout 1000 tests/vnet/record_during_run.sh "$id" 25 depthreal > "$OUT/$id.log" 2>&1; rc=$?
  [ $rc = 75 ] || break; sleep 3
done
say "rosbag $id rc=$rc $(grep -hE 'record_rc=|RECORD_OK|RECORD_FAIL' "$OUT/$id.log" integ/logs/rosbag_vnet_20261201/$id/watch.log integ/logs/rosbag_vnet_20261201/$id/record.log 2>/dev/null | cut -c1-120 | tr '\n' ' ') PASS=$(grep -c '^\[PASS\]' runs/$id/driver.log 2>/dev/null) FAIL=$(grep -c '^\[FAIL\]' runs/$id/driver.log 2>/dev/null)"
G="$REPO/experiments/d15_field_run_20261130_H1m7/integ/field/bundle_v6h/edge_real_bundle_v6h"; S="$REPO/experiments/d21_stall_window_20261201_S4k8/integ/field/bundle_v6s1/edge_real_bundle_v6s1"
exec 7>>"$L"; flock -w 1800 7 || { say "extra NOT_RUN 잠금"; exit 75; }
set +u; source /opt/ros/humble/setup.bash && source "$REPO/capstone_ws/install/setup.bash" || { say "NOT_RUN setup"; exit 4; }; set -u
one() { local n=$1 rc note=OK; shift; "$@" > "$OUT/$n.log" 2>&1 7>&-; rc=$?; [ $rc = 0 ] || note="FAIL(rc=$rc)"
  grep -qE '^Ran [1-9][0-9]* test' "$OUT/$n.log" || note="FAIL(시험 0개)"; grep -qE 'skipped=' "$OUT/$n.log" && note="FAIL(건너뜀)"
  say "$n $note $(grep -E '^Ran|^OK|^FAILED' "$OUT/$n.log" | tr '\n' ' ')"; }
for t in test_depth_map test_field_check test_depth_layer test_floor_calibration test_range_check; do one $t timeout 120 python3 -s -B tests/depth/$t.py; done
mkdir "$OUT/work/tree" "$OUT/work/s1" "$OUT/work/h"
EDGE_TEST_DIR="$OUT/work/tree" one launch_tree timeout 120 unshare -rn bash -c "ip link set lo up; exec python3 -s -B integ/tests_ros/test_edge_real_launch.py '$ROOT'"
EDGE_TEST_DIR="$OUT/work/s1" one launch_bundle_v6s1 timeout 120 unshare -rn bash -c "ip link set lo up; exec python3 -s -B integ/tests_ros/test_edge_real_launch.py '$S'"
for b in "$S" "$G"; do r=$(cd "$(dirname "$b")" && sha256sum -c --quiet ./*.sha256 && cd "$b" && sha256sum -c --quiet SHA256SUMS && echo CHECKSUM_OK); say "$(basename "$b") ${r:-CHECKSUM_FAIL} $(cut -c1-16 "$(dirname "$b")"/*.sha256)"; done
sha256sum -c --quiet baseline/v7_source_88.sha256 && say "baseline v7_source_88 OK" || say "baseline FAIL"
say DONE
