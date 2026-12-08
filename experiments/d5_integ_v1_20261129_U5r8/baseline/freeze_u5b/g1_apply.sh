#!/usr/bin/env bash
# G1: 통합 사본(f8 복사 직후)에 패치를 정해진 순서로 적용한다. 한 번만 실행한다. 거부 조각·예상 해시 불일치면 중단.
# 순서: Claude-04 계획 §2의 1–5 → Claude-05 A1 → A4 → A4 시험 이관 → 6·7 → 새 시험 파일 복사(8) → 9 → P9r4.
set -u
EXP=/home/USER_NAME/school/2026-2/Capstone1_limo/experiments
I="$EXP/d5_integ_v1_20261129_U5r8"
(cd "$I" && sha256sum -c --quiet baseline/f8_candidate.sha256 && sha256sum -c --quiet baseline/f8_analysis.sha256) || { echo "NOT_PRISTINE_F8_COPY"; exit 2; }
(cd "$EXP" && sha256sum -c --quiet d5_integ_prep_20261129_R7m3/baseline/integration_patches.sha256 \
  && sha256sum -c --quiet d5_integ_prep_20261129_R7m3/baseline/integration_tests.sha256 \
  && sha256sum -c --quiet d5_integ_prep_20261129_R7m3/baseline/integration_webtests.sha256) || { echo "INPUT_HASH_MISMATCH"; exit 2; }
for pair in d6_automap_v1_plan_20261129_K5m3/patches/A1_p1_frontier_launch.patch:c955f689264c840b \
  d6_automap_v1_plan_20261129_K5m3/patches/A4_d6_hook1_deploy_guard.patch:c61427446743ae32 \
  d6_automap_v1_plan_20261129_K5m3/patches/A4_tests_migration.patch:8c23711f9df55064 \
  d5_clk_4c_prebeat_20261129_P9r4/proposed/step11_prebeat.patch:64a1de35ef01e8fd; do
  [ "$(sha256sum "$EXP/${pair%:*}" | cut -c1-16)" = "${pair#*:}" ] || { echo "PATCH_HASH_MISMATCH ${pair%:*}"; exit 2; }
done
step() {
  local p="$1" out
  out="$(patch -d "$I" -p1 --forward --no-backup-if-mismatch --dry-run -i "$EXP/$p" 2>&1)" || { echo "REJECT $p"; echo "$out"; exit 3; }
  out="$(patch -d "$I" -p1 --forward --no-backup-if-mismatch -i "$EXP/$p" 2>&1)" || { echo "APPLY_FAIL $p"; echo "$out"; exit 3; }
  echo "OK $p fuzz=$(echo "$out" | grep -c fuzz)"; echo "$out" | grep -E "offset|fuzz" | sed 's/^/    /'
}
step d5_web_v3_20261129_V9t4/patches/web_integration_fleet_control_b04.patch
step d5_p0fix_v1_20261129_M3t7/proposed/web_gate_merge.patch
step d5_wd_fix_prep_20261129_B4k7/patches/product_wd_server_binding_v2.patch
step d5_wd_reg_fix_prep_20261129_C9w4/patches/agent_edge_connected_v2.patch
step d5_integ_prep_20261129_R7m3/patches/gate_edge_heartbeat_validity.patch
for pair in candidate/gate/goal_gate_core.py:b87e1dae candidate/gate/goal_gate_node.py:9e400a2d candidate/gate/watchdog_bridge.py:20861190 \
  candidate/edge_link/edge_watchdog_relay.py:68df78d2 candidate/fleet_control/agent/limo_robot_agent/limo_robot_agent/distributed_adapter.py:805818c9; do
  [ "$(sha256sum "$I/${pair%:*}" | cut -c1-8)" = "${pair#*:}" ] || { echo "EXPECTED_HASH_MISMATCH ${pair%:*}"; exit 4; }
done
echo "expected hashes after 1-5: 5/5"
step d6_automap_v1_plan_20261129_K5m3/patches/A1_p1_frontier_launch.patch
step d6_automap_v1_plan_20261129_K5m3/patches/A4_d6_hook1_deploy_guard.patch
step d6_automap_v1_plan_20261129_K5m3/patches/A4_tests_migration.patch
step d5_i1_prep_20261129_Q6w2/patches/i1_harness.patch
step d5_wd_fix_prep_20261129_B4k7/patches/regress_harness.patch
n=0
while read -r h src; do
  rel="${src#*/}"
  if [ -e "$I/$rel" ]; then [ "$(sha256sum "$I/$rel" | cut -c1-64)" = "$h" ] || { echo "CLASH $rel"; exit 5; }; continue; fi
  mkdir -p "$I/$(dirname "$rel")"; cp -p "$EXP/$src" "$I/$rel"; [ "$(sha256sum "$I/$rel" | cut -c1-64)" = "$h" ] || { echo "COPY_MISMATCH $rel"; exit 5; }; n=$((n+1))
done < <(cat "$EXP/d5_integ_prep_20261129_R7m3/baseline/integration_tests.sha256" "$EXP/d5_integ_prep_20261129_R7m3/baseline/integration_webtests.sha256")
echo "new files copied: $n"
step d5_integ_prep_20261129_R7m3/patches/reg_repeat_armed_v2.patch
step d5_clk_4c_prebeat_20261129_P9r4/proposed/step11_prebeat.patch
# G2 실행기: 통합 계획이 지정한 Claude-04의 reg_unit_v3.sh
[ ! -e "$I/analysis/reg_unit_v3.sh" ] && cp -p "$EXP/d5_integ_prep_20261129_R7m3/tools/reg_unit_v3.sh" "$I/analysis/reg_unit_v3.sh" && echo "copied analysis/reg_unit_v3.sh"
echo "rejects: $(find "$I" -name '*.rej' -o -name '*.orig' | wc -l)"
echo "G1_APPLY_DONE $(date -Is)"
