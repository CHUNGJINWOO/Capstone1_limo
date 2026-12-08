#!/usr/bin/env bash
# [appr02] 깨끗한 V4 복사본에 승인 패치 묶음을 fuzz 0으로 적용한 뒤 시험한다. 적용·쓰기 권한·문법 확인에 실패할 때만 중단한다.
# A: 게이트 단위·webtests 전부. B: 영향 받은 기존 Fleet 시험(안전 파일 포함)을 제품의 지도 검사를 모두 켠 채 실행(A 결과와 무관하게 실행).
# 시험 전용 전제는 4_tests.patch의 tests/d8_approval_fixture.py와 시험 계정 변경(T1)이며 제품 권한·설정은 바꾸지 않는다.
# 공용 잠금, nice 19·2코어, 네트워크·PID·마운트 격리, 전체 상한 8분, 파일을 지우지 않는다. 사용: tools/run_appr02.sh <새 실행 이름>
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); EXP=$(dirname "$HERE"); V4="$EXP/d9_integ_v4_20261130_J3r8"; P="$HERE/submit/r5_approval"; OUT="$HERE/logs/$NAME"
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2
START=$SECONDS; NODE_DIR=$(dirname "$(command -v node)")
say() { echo "$*" | tee -a "$OUT/summary.txt"; }
hashes() { (cd "$1" && find candidate tests webtests -type f ! -path '*/__pycache__/*' ! -path 'candidate/central/runs/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum); }
say "start $(date +%T)"
mkdir "$OUT/snap"; for s in candidate tests webtests; do cp -r --no-preserve=mode "$V4/$s" "$OUT/snap/$s"; done
chmod u+x "$OUT/snap/webtests/run.sh"
[ -z "$(find "$OUT/snap" ! -perm -u+w -print -quit)" ] || { say "STOP: 쓰기 권한 없는 사본"; exit 1; }
hashes "$OUT/snap" > "$OUT/v4_before_patch.sha256"
for f in 1_server 2_api_ui 3_panel 4_tests; do
  sha256sum "$P/$f.patch" >> "$OUT/patches.sha256"
  (cd "$OUT/snap" && patch -p1 --fuzz=0 --no-backup-if-mismatch -i "$P/$f.patch") >> "$OUT/apply.log" 2>&1 || { say "STOP: patch apply FAILED $f"; exit 1; }
done
hashes "$OUT/snap" > "$OUT/snap.sha256"
say "patches applied (fuzz 0); V4 copy $(sha256sum "$OUT/v4_before_patch.sha256" | cut -c1-12) -> patched $(sha256sum "$OUT/snap.sha256" | cut -c1-12)"
box() { local left=$((470-(SECONDS-START))); [ $left -gt 5 ] || return 124; [ $left -lt $1 ] || left=$1
  env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH="$NODE_DIR:/usr/bin:/bin:/usr/local/bin" LANG=C.UTF-8 \
    nice -n 19 taskset -c 0-1 timeout --kill-after=5 "$left" unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && cd '$OUT/snap' && $2" 9>&-; }
BAD=0
one() { local rc note=OK; box 60 "$3" > "$OUT/$1.log" 2>&1; rc=$?
  [ $rc = 0 ] || note="FAIL(rc=$rc)"
  if [ "$2" = py ]; then grep -qE '^Ran [1-9][0-9]* test' "$OUT/$1.log" || note="FAIL(시험 0개·NOT_RUN rc=$rc)"; grep -qE 'skipped=|expected failures=' "$OUT/$1.log" && note="FAIL(건너뜀)"; fi
  [ "$note" = OK ] || BAD=1; say "$1 $note $(grep -E '^Ran |^FAILED|passed|^Ran [0-9]+, failed' "$OUT/$1.log" | tail -n2 | tr '\n' ' ')"; }
one gate_unit py "python3 -s -B tests/test_d5_unit.py"
one safety_sp1 py "python3 -s -B tests/test_sp1.py"
for t in "$OUT"/snap/webtests/test_*.py; do m=$(basename "$t" .py); one "web_$m" py "D5_TREE='$OUT/snap/candidate' webtests/run.sh candidate/fleet_control $m"; done
for t in "$OUT"/snap/webtests/test_*.cjs; do m=$(basename "$t" .cjs); one "js_$m" js "node webtests/$m.cjs candidate/fleet_control/server/fleet_server/static"; done
say "A done elapsed=$((SECONDS-START))s bad=$BAD"
MODS="test_safety_context_v1 test_safety_context_v1_regression test_safety_context_v1_sync test_safety_context_types test_safety_regression_fixture test_r3_r4_server_safety test_r3_r4_contract test_r3_r4_http test_safety_context_v1_http test_server_agent_safety_e2e test_gate_boot_replay_guard test_gate_r7_recovery test_phase20_gate_pending test_phase20_gate_state_sequences test_phase20r_lease_contract test_phase20r_recovery_v1 test_phase3_exception_guards test_r8_active_continuation test_recovery test_terminal_race test_watchdog_admission test_agent_safety_v1 test_agent_server_contract_20261123 test_web_mapping_session test_static_dashboard test_d4_integration test_phase5_guide test_map_registry test_map_registry_atomicity test_map_registry_http_e2e test_map_registry_http_upload test_map_registry_phase2b test_map_upload_resources test_map_upload_load test_map_areas test_map_save test_map_save_worker test_registry_authoring_api test_orphan_diagnostics test_slam_upload_auth test_phase45_fix_20261121 test_phase45_independent_20261121 test_phase45_crosslink_http_20261121 test_manual_locked_chain_isolated_20261120 test_ros2_isolated_action test_ros2_late_goal_reconciliation"
mkdir "$OUT/fc"; cp -r "$OUT/snap/candidate/fleet_control/." "$OUT/fc/"
box 470 "python3 -s -B '$HERE/tools/reg03_regress.py' '$OUT/fc' '$OUT/B.json' /tmp/work $MODS" > "$OUT/B.log" 2>&1; rc=$?
say "B rc=$rc $(tail -n1 "$OUT/B.log")"
python3 -I -B - "$HERE/logs/reg01/base.json" "$HERE/logs/reg03/A.json" "$OUT/B.json" "$OUT/B.log" "$MODS" > "$OUT/B_compare.txt" <<'PY'
import json, sys
from pathlib import Path
base, r3 = (json.load(open(p))['tests'] for p in sys.argv[1:3])
want = sys.argv[5].split()
if Path(sys.argv[3]).is_file():
    new = json.load(open(sys.argv[3]))['tests']
else:                                   # 시간 상한 등으로 결과 파일이 없으면 로그의 줄 단위 상태만
    new = {l.split()[0]: {'status': l.split()[1], 'failed': []} for l in open(sys.argv[4]) if l.startswith('test_') and len(l.split()) == 2}
print('NOT_RUN:', [m for m in want if m not in new])
for n in want:
    if n not in new:
        continue
    b, o, c = base.get(n, {}), r3.get(n, {}), new[n]
    extra = sorted(set(c.get('failed', [])) - set(b.get('failed', [])))
    print(f"{n} V3e={b.get('status')} reg03={o.get('status')}({len(o.get('failed', []))}) now={c['status']}({len(c.get('failed', []))}) new_vs_V3e={len(extra)}")
    for x in extra[:6]:
        print('   +', x)
PY
tee -a "$OUT/summary.txt" < "$OUT/B_compare.txt"
say "end elapsed=$((SECONDS-START))s A_bad=$BAD (단위·기존 시험만. V3e 비교는 이전 reg01 결과. ROS 런타임·Gazebo·RMF·브라우저·실차 아님)"
