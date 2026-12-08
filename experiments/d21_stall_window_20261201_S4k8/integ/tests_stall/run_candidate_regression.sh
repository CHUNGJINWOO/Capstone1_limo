#!/usr/bin/env bash
# [12-01] STALL 후보(v6s1) 회귀: 핵심 단위 → Depth·묶음·노드 시험 → 가상망(창 켬·끔, 정체 시나리오). 격리 환경만(LIMO·모터·호스트 NIC 없음).
# 공용 잠금은 시험마다 잡고 놓는다(다른 에이전트가 사이에 쓸 수 있다). 잠금 때문에 못 시작하면(75) 새 run_id로 다시 시도한다.
# 사용: integ/tests_stall/run_candidate_regression.sh <새 태그>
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

# 2) Depth·묶음·노드 시험(프로세스 미기동 또는 가짜 ros2, 전용 netns)
D15="$REPO/experiments/d15_field_run_20261130_H1m7"
H="$D15/integ/field/bundle_v6h/edge_real_bundle_v6h"; C="$ROOT/integ/field/bundle_v6s1/edge_real_bundle_v6s1"
exec 7>>"$L"; flock -w 1800 7 || { say "extra NOT_RUN 잠금"; exit 75; }
(
  set +u; source /opt/ros/humble/setup.bash && source "$REPO/capstone_ws/install/setup.bash" || { say "extra NOT_RUN setup"; exit 4; }; set -u
  one() { local n=$1 rc note=OK; shift; "$@" > "$OUT/$n.log" 2>&1; rc=$?; [ $rc = 0 ] || note="FAIL(rc=$rc)"
    grep -qE '^Ran [1-9][0-9]* test' "$OUT/$n.log" || note="FAIL(시험 0개)"; grep -qE 'skipped=' "$OUT/$n.log" && note="FAIL(건너뜀)"
    say "$n $note $(grep -E '^Ran|^OK|^FAILED' "$OUT/$n.log" | tr '\n' ' ')"; }
  for t in test_depth_map test_field_check test_depth_layer test_floor_calibration test_range_check; do one $t timeout 120 python3 -s -B tests/depth/$t.py; done
  one test_stall_site_check timeout 120 python3 -s -B "$D15/tests/stall/test_stall_site_check.py"
  mkdir "$OUT/work/launch" "$OUT/work/tools" "$OUT/work/roslog"
  EDGE_TEST_DIR="$OUT/work/launch" one launch_v6s1 timeout 120 unshare -rn bash -c "ip link set lo up; exec python3 -s -B integ/tests_ros/test_edge_real_launch.py '$C'"
  EDGE_TEST_DIR="$OUT/work/tools" one bundle_h_vs_s1 timeout 300 unshare -rn bash -c "ip link set lo up; exec python3 -s -B integ/tests_stall/test_bundle_candidate.py '$H' '$C'"
  cmp "$C/candidate/safety/stall_detector_node.py" "$D15/integ/stall_window_20261201/candidate/stall_detector_node.py" && say "node_in_bundle=replayed_candidate OK" || say "node_in_bundle FAIL"
  ROS_LOG_DIR="$OUT/work/roslog" one node_window_unit timeout 120 unshare -rn bash -c "ip link set lo up; exec python3 -s -B '$D15/integ/stall_window_20261201/test_window_unit.py'"
  say "bundle_v6s1 $(cd integ/field/bundle_v6s1 && sha256sum -c --quiet *.sha256 && cd edge_real_bundle_v6s1 && sha256sum -c --quiet SHA256SUMS && echo CHECKSUM_OK) $(cut -c1-16 integ/field/bundle_v6s1/*.sha256) pycache=$(find "$C" -name __pycache__ | wc -l)"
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
NOISE="D5_MOCK_LIDAR_NOISE=$ROOT/fixtures/stall/lidar_static_noise_f5_190834.csv"
# 정체 시나리오: (창 끔·켬) × (잡음 없음 = 시나리오 양성 대조, 실차 정지 잡음 = 미감지 재현)
vnet stall_off_clean i1_stall
vnet stall_off_noise i1_stall $NOISE
vnet stall_on_noise i1_stall D5_STALL_WINDOW=0.8 $NOISE
vnet stall_on_clean i1_stall D5_STALL_WINDOW=0.8
# 기존 기능 회귀
vnet func_off func $FIX
vnet func_on func $FIX D5_STALL_WINDOW=0.8
vnet func_on_noise func $FIX D5_STALL_WINDOW=0.8 $NOISE
vnet vsave_on vsave $FIX D5_STALL_WINDOW=0.8
vnet ta_on ta D5_CLOCK_REPROVE=10 D5_WHEEL_STATIONARY=1 D5_TA_B1=1 D5_REAL_CAMERA=1 D5_RUN_LIMIT_S=900 D5_STALL_WINDOW=0.8
vnet scancm_on scancm $FIX D5_EXPECT_LIDAR=1 D5_STALL_WINDOW=0.8
say DONE
