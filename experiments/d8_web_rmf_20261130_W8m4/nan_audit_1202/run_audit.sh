#!/usr/bin/env bash
# [Claude-04] 공용 잠금, 격리 namespace(/tmp tmpfs, 외부망 없음). 사용: run_audit.sh <새 태그>
set -u
TAG=${1:?태그}; HERE=$(cd "$(dirname "$0")" && pwd); OUT="$HERE/runs/$TAG"; mkdir -p "$HERE/runs" && mkdir "$OUT" || exit 2
E=/home/USER_NAME/school/2026-2/Capstone1_limo/experiments
B=$E/d21_stall_window_20261201_S4k8/integ/field/bundle_v6s1/edge_real_bundle_v6s1; C=$E/d24_integ_stallwin_20261201_C3n2/candidate
NODE_DIR=$(dirname "$(command -v node)"); WT=$E/d8_web_rmf_20261130_W8m4/web_status_1202/tree_base/webtests
(cd "$HERE" && sha256sum test_nonfinite.py test_web_nan_roundtrip.py run_audit.sh) > "$OUT/inputs.sha256"
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w 900 9 || { echo LOCK_BUSY; exit 75; }
say() { echo "$(date +%T) $*" | tee -a "$OUT/summary.txt"; }
one() {  # one <log> <env...> -- <command>
  local log=$1; shift
  env -i HOME=/tmp PATH="$NODE_DIR:/usr/bin:/bin" LANG=C.UTF-8 nice -n 15 taskset -c 0-1 timeout 420 unshare -rnmpf --mount-proc bash -c \
    "mount -t tmpfs tmpfs /tmp && ip link set lo up && cd /tmp && set +u && source /opt/ros/humble/setup.bash && export PYTHONDONTWRITEBYTECODE=1 BUNDLE=$B CAND=$C && $*" > "$OUT/$log.log" 2>&1 9>&-
}
# 양성 대조 먼저: 방어를 지운 사본에서는 해당 시험이 실패해야 한다.
ok_controls=1
for pair in clamp:Watchdog.test_clamp_output_is_finite_and_within_static arbiter:Arbiter binder:Binder watchdog:Watchdog.test_nonfinite_twist_is_never_forwarded view:WebView; do
  m=${pair%%:*}; t=${pair#*:}
  one "control_$m" "MUTATE=$m PYTHONPATH=\$PYTHONPATH:$HERE python3 -s -m unittest test_nonfinite.$t"; rc=$?
  if [ $rc = 1 ] && grep -qE '^(FAIL|ERROR):' "$OUT/control_$m.log"; then say "control $m DETECTED"; else say "control $m MISSED rc=$rc"; ok_controls=0; fi
done
[ $ok_controls = 1 ] || say "TOOL_INCOMPLETE"
one properties "PYTHONPATH=\$PYTHONPATH:$HERE python3 -s -m unittest -v test_nonfinite"; say "properties rc=$? $(grep -E '^Ran |^OK|^FAILED' "$OUT/properties.log" | tr '\n' ' ')"
grep -E '^\[F|^(FAIL|ERROR):|Falsifying' -A3 "$OUT/properties.log" | head -40 | tee -a "$OUT/summary.txt"
one web "PYTHONPATH=\$PYTHONPATH:$C/fleet_control/server:$C/fleet_control/agent/limo_robot_agent:$C/fleet_control/rmf_adapter:$C/fleet_control/tests:$WT:$HERE D5_TREE=$C python3 -s -m unittest -v test_web_nan_roundtrip"; say "web rc=$? $(grep -E '^Ran |^OK|^FAILED' "$OUT/web.log" | tr '\n' ' ')"
grep -E '^\[W' "$OUT/web.log" | tee -a "$OUT/summary.txt"
(cd "$HERE" && sha256sum -c --quiet "$OUT/inputs.sha256") && say "inputs unchanged" || say INPUTS_CHANGED
say DONE
