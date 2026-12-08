#!/usr/bin/env bash
# [12-01] v6h 회귀의 2단계(Depth 시험 + 묶음 launch·도구 시험). run_v6h_regression.sh의 첫 실행에서는 `set -u` 상태로 ROS setup.bash를
# source해 이 단계가 한 건도 실행되지 않고 끝났다(NOT_RUN). 그 부분만 따로 실행한다. 프로세스 미기동 또는 가짜 ros2, 전용 netns.
# 사용: integ/tests_v6h/run_v6h_extra.sh <새 태그>
set -u
TAG=${1:?태그}; ROOT=$(cd "$(dirname "$0")/../.." && pwd); REPO=$(cd "$ROOT/../.." && pwd)
OUT="$ROOT/integ/logs/$TAG"; L="/tmp/d5-testbench-$(id -u).lock"
mkdir "$OUT" "$OUT/work" || exit 2
cd "$ROOT" || exit 2
say() { echo "$(date +%T) $*" | tee -a "$OUT/summary.txt"; }
G="$ROOT/integ/field/bundle_v6g/edge_real_bundle_v6g"; H="$ROOT/integ/field/bundle_v6h/edge_real_bundle_v6h"
exec 7>>"$L"; flock -w 1800 7 || { say "NOT_RUN 잠금"; exit 75; }
set +u; source /opt/ros/humble/setup.bash && source "$REPO/capstone_ws/install/setup.bash" || { say "NOT_RUN setup"; exit 4; }; set -u
BAD=0
one() {   # one <이름> <명령...>: 종료 0 + 시험 1개 이상 + 건너뜀 없음
  local n=$1 rc note=OK; shift
  "$@" > "$OUT/$n.log" 2>&1 7>&-; rc=$?
  [ $rc = 0 ] || note="FAIL(rc=$rc)"
  grep -qE '^Ran [1-9][0-9]* test' "$OUT/$n.log" || note="FAIL(시험 0개)"
  grep -qE 'skipped=' "$OUT/$n.log" && note="FAIL(건너뜀)"
  [ "$note" = OK ] || BAD=1
  say "$n $note $(grep -E '^Ran|^OK|^FAILED' "$OUT/$n.log" | tr '\n' ' ')"
}
for t in test_depth_map test_field_check test_depth_layer test_floor_calibration test_range_check; do
  one $t timeout 120 python3 -s -B tests/depth/$t.py
done
for b in "$G" "$H"; do
  n=$(basename "$b"); mkdir "$OUT/work/$n"
  EDGE_TEST_DIR="$OUT/work/$n" one launch_$n timeout 120 unshare -rn bash -c "ip link set lo up; exec python3 -s -B integ/tests_ros/test_edge_real_launch.py '$b'"
done
EDGE_TEST_DIR="$OUT/work" one bundle_tools timeout 300 unshare -rn bash -c "ip link set lo up; exec python3 -s -B integ/tests_v6h/test_bundle_tools.py '$G' '$H'"
for v in g h; do
  r=$(cd integ/field/bundle_v6$v && sha256sum -c --quiet *.sha256 && cd edge_real_bundle_v6$v && sha256sum -c --quiet SHA256SUMS && echo CHECKSUM_OK) || BAD=1
  say "bundle_v6$v ${r:-CHECKSUM_FAIL} $(cut -c1-16 integ/field/bundle_v6$v/*.sha256)"
done
say "pycache_in_bundles=$(find "$G" "$H" -name __pycache__ | wc -l) RESULT=$([ $BAD = 0 ] && echo PASS || echo FAIL)"
exit $BAD
