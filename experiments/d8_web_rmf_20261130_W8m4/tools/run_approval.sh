#!/usr/bin/env bash
# [지도 승인 시험] approval/work의 복사본만 실행한다. A: 게이트 단위·webtests 전부. B: 바뀐 서버 코드에 닿는 기존 Fleet 시험 파일(이전 실행 reg01의 V3e 결과와 비교, T1 적용 사본).
# 공용 잠금, nice 19·2코어, 네트워크·PID·마운트 격리, 전체 상한 5분. 파일을 지우지 않는다. 사용: tools/run_approval.sh <새 실행 이름>
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); SRC="$HERE/approval/work"; OUT="$HERE/logs/$NAME"
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2
START=$SECONDS; NODE_DIR=$(dirname "$(command -v node)")
say() { echo "$*" | tee -a "$OUT/summary.txt"; }
mkdir "$OUT/snap"; for s in candidate tests webtests; do cp -r "$SRC/$s" "$OUT/snap/$s"; done
(cd "$OUT/snap" && find . -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/snap.sha256"
box() { local left=$((290-(SECONDS-START))); [ $left -gt 5 ] || return 124; [ $left -lt $1 ] || left=$1
  env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH="$NODE_DIR:/usr/bin:/bin:/usr/local/bin" LANG=C.UTF-8 \
    nice -n 19 taskset -c 0-1 timeout --kill-after=5 "$left" unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && cd '$OUT/snap' && $2" 9>&-; }
BAD=0
one() { local rc note=OK; box 60 "$3" > "$OUT/$1.log" 2>&1; rc=$?
  [ $rc = 0 ] || note="FAIL(rc=$rc)"
  if [ "$2" = py ]; then grep -qE '^Ran [1-9][0-9]* test' "$OUT/$1.log" || note="FAIL(시험 0개·NOT_RUN rc=$rc)"; grep -qE 'skipped=|expected failures=' "$OUT/$1.log" && note="FAIL(건너뜀)"; fi
  [ "$note" = OK ] || BAD=1; say "$1 $note $(grep -E '^Ran |^FAILED|passed|^Ran [0-9]+, failed' "$OUT/$1.log" | tail -n2 | tr '\n' ' ')"; }
one gate_unit py "python3 -s -B tests/test_d5_unit.py"
one safety_sp1 py "python3 -s -B tests/test_sp1.py"
for f in "$OUT"/snap/webtests/test_*.py; do m=$(basename "$f" .py); one "web_$m" py "D5_TREE='$OUT/snap/candidate' webtests/run.sh candidate/fleet_control $m"; done
for f in "$OUT"/snap/webtests/test_*.cjs; do m=$(basename "$f" .cjs); one "js_$m" js "node webtests/$m.cjs candidate/fleet_control/server/fleet_server/static"; done
say "A done elapsed=$((SECONDS-START))s bad=$BAD"
say "입력: V4(integ/11) + 승인 P1·P2·P3·문구 + 시험 전용 합성 전제. 입력 해시 snap.sha256=$(sha256sum "$OUT/snap.sha256" | cut -c1-12)"
MODS="test_agent_server_contract_20261123 test_d4_integration test_map_save test_map_save_worker test_map_registry_atomicity test_map_registry_http_e2e test_map_areas test_map_registry test_map_upload_resources test_phase5_guide test_map_registry_http_upload test_phase45_independent_20261121 test_map_registry_phase2b test_orphan_diagnostics test_phase45_fix_20261121 test_slam_upload_auth test_map_upload_load test_phase45_crosslink_http_20261121 test_registry_authoring_api test_r3_r4_http test_recovery test_static_dashboard test_server_agent_safety_e2e test_web_mapping_session test_safety_context_v1 test_safety_context_v1_http test_manual_locked_chain_isolated_20261120 test_ros2_isolated_action test_ros2_late_goal_reconciliation test_agent_safety_v1 test_gate_boot_replay_guard test_gate_r7_recovery test_phase20_gate_pending test_phase20_gate_state_sequences test_phase20r_lease_contract test_phase20r_recovery_v1 test_phase3_exception_guards test_r3_r4_contract test_r3_r4_server_safety test_r8_active_continuation test_safety_context_types test_safety_context_v1_regression test_safety_context_v1_sync test_safety_regression_fixture test_terminal_race test_watchdog_admission"
mkdir "$OUT/t1"; cp -r "$OUT/snap/candidate" "$OUT/t1/candidate"
T1="$HERE/submit/r2/T1_regression_test_accounts/T1.patch"
(cd "$OUT/t1" && patch -p1 --fuzz=0 --no-backup-if-mismatch -i "$T1") > "$OUT/T1_apply.log" 2>&1 || { say "T1 apply FAILED"; exit 1; }
say "B: 시험 계정만 바꾼 T1 적용 사본(제품 권한 무변경), 제품의 지도 검사는 모두 켜짐"
box 280 "python3 -s -B '$HERE/tools/reg03_regress.py' '$OUT/t1/candidate/fleet_control' '$OUT/B.json' /tmp/work $MODS" > "$OUT/B.log" 2>&1; rc=$?
say "B rc=$rc $(tail -n1 "$OUT/B.log")"
if [ -f "$OUT/B.json" ] && [ -f "$HERE/logs/reg01/base.json" ]; then
  python3 -I -B - "$HERE/logs/reg01/base.json" "$OUT/B.json" > "$OUT/B_compare.txt" <<'PY'
import json, sys
base, new = (json.load(open(p))['tests'] for p in sys.argv[1:3])
for n in sorted(new):
    a, b = base.get(n, {}), new[n]
    if (a.get('status'), a.get('ran'), a.get('failed')) != (b.get('status'), b.get('ran'), b.get('failed')):
        print(n, a.get('status'), a.get('ran'), '->', b.get('status'), b.get('ran'), 'new_failed=%s' % sorted(set(b.get('failed', [])) - set(a.get('failed', []))))
for n in sorted(new):
    if new[n]['status'] != 'PASS':
        print('NOT_PASS', n, new[n]['status'], len(new[n].get('failed', [])))
print('compared', len(new), 'files against reg01 V3e (earlier run)')
PY
  tee -a "$OUT/summary.txt" < "$OUT/B_compare.txt"
else say "B 비교 불가(NOT_RUN 또는 reg03 결과 없음)"; fi
say "end elapsed=$((SECONDS-START))s A_bad=$BAD (단위·기존 시험만. ROS 런타임·Gazebo·RMF·브라우저·실차 아님)"
