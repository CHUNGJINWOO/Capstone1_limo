#!/usr/bin/env bash
# 통합 준비 확인(읽기 전용 원본, 임시 사본에만 적용). 빌드·문법 검사·시험 없음. 만든 폴더는 지우지 않는다.
set -u
EXP=/home/USER_NAME/school/2026-2/Capstone1_limo/experiments
F8="$EXP/d5_clk_4c_fix_20261129_F8n6"
HERE="$(cd "$(dirname "$0")" && pwd)"
M="$(mktemp -d "$HERE/merge_XXXXXX")"
echo "merge_dir=$M"
(cd "$F8" && cat baseline/candidate.sha256 baseline/analysis.sha256 | cut -c67- | sed 's#^\./##' | xargs -d '\n' cp --parents -t "$M") || { echo COPY_FAIL; exit 2; }
(cd "$M" && sha256sum -c --quiet "$F8/baseline/candidate.sha256" && sha256sum -c --quiet "$F8/baseline/analysis.sha256") && echo "copy matches f8 baseline" || { echo COPY_MISMATCH; exit 2; }
P=(
 d5_web_v3_20261129_V9t4/patches/web_integration_fleet_control_b04.patch
 d5_p0fix_v1_20261129_M3t7/proposed/web_gate_merge.patch
 d5_wd_fix_prep_20261129_B4k7/patches/product_wd_server_binding_v2.patch
 d5_wd_reg_fix_prep_20261129_C9w4/patches/agent_edge_connected_v2.patch
 d5_integ_prep_20261129_R7m3/patches/gate_edge_heartbeat_validity.patch
)
step() {
  local p="$1" out rc
  out="$(patch -d "$M" -p1 --forward --no-backup-if-mismatch --dry-run -i "$EXP/$p" 2>&1)"; rc=$?
  if [ $rc != 0 ]; then echo "REJECT $(basename "$p")"; echo "$out" | grep -E "FAILED|reject|checking" | head -20; return 1; fi
  out="$(patch -d "$M" -p1 --forward --no-backup-if-mismatch -i "$EXP/$p" 2>&1)" || { echo "APPLY_FAIL $(basename "$p")"; return 1; }
  echo "OK $(basename "$p") files=$(grep -c '^+++ ' "$EXP/$p") offset=$(echo "$out" | grep -c offset) fuzz=$(echo "$out" | grep -c fuzz)"
  echo "$out" | grep -E "offset|fuzz" | sed 's/^/    /' | head -6
}
for p in "${P[@]}"; do step "$p" || exit 3; done
echo "--- expected hashes after 1-5 (peer plan)"
for pair in candidate/gate/goal_gate_core.py:b87e1dae candidate/gate/goal_gate_node.py:9e400a2d candidate/gate/watchdog_bridge.py:20861190 \
  candidate/edge_link/edge_watchdog_relay.py:68df78d2 candidate/fleet_control/agent/limo_robot_agent/limo_robot_agent/distributed_adapter.py:805818c9; do
  f="${pair%:*}"; got="$(sha256sum "$M/$f" | cut -c1-8)"; [ "$got" = "${pair#*:}" ] && echo "MATCH $got $f" || echo "DIFF got=$got want=${pair#*:} $f"
done
for p in d6_automap_v1_plan_20261129_K5m3/patches/A1_p1_frontier_launch.patch d6_automap_v1_plan_20261129_K5m3/patches/A4_d6_hook1_deploy_guard.patch \
  d6_automap_v1_plan_20261129_K5m3/patches/A4_tests_migration.patch d5_i1_prep_20261129_Q6w2/patches/i1_harness.patch \
  d5_wd_fix_prep_20261129_B4k7/patches/regress_harness.patch; do step "$p" || exit 3; done
echo "--- copy new test files (peer step 8)"
n=0; clash=0
while read -r h src; do
  rel="${src#*/}"
  if [ -e "$M/$rel" ]; then [ "$(sha256sum "$M/$rel" | cut -c1-64)" = "$h" ] || { echo "CLASH $rel (exists with different content)"; clash=$((clash+1)); }; continue; fi
  mkdir -p "$M/$(dirname "$rel")"; cp "$EXP/$src" "$M/$rel"; n=$((n+1))
done < <(cat "$EXP/d5_integ_prep_20261129_R7m3/baseline/integration_tests.sha256" "$EXP/d5_integ_prep_20261129_R7m3/baseline/integration_webtests.sha256")
echo "copied=$n clash=$clash"
for p in d5_integ_prep_20261129_R7m3/patches/reg_repeat_armed_v2.patch d5_clk_4c_prebeat_20261129_P9r4/proposed/step11_prebeat.patch; do step "$p" || exit 3; done
echo "--- result manifest"
(cd "$M" && find candidate tests analysis security webtests webtools -type f 2>/dev/null | LC_ALL=C sort | xargs sha256sum > "$M.sha256"); echo "files=$(wc -l < "$M.sha256") manifest=$(sha256sum "$M.sha256" | cut -c1-16)"
find "$M" -name '*.rej' -o -name '*.orig' | head
