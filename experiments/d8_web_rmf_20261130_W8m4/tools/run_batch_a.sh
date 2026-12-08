#!/usr/bin/env bash
# [D8 단위 묶음 a] S1 새 판·S1b·S2·S2b·S2c·S2all과 V3e 사본. ROS·DDS 없음(rclpy가 필요한 test_depth_start·test_adapter_reconcile은
# 이 묶음에서 실행하지 않는다). 공용 잠금, nice 19·2코어, 새 network/mount namespace, 전체 280 s 상한.
# 규칙: 시작과 끝에 해시를 남긴다. 첫 번째 예상 밖 결과에서 멈춘다. 같은 실행에서 고쳐 다시 시험하지 않는다.
# 사용: tools/run_batch_a.sh <새 실행 이름>   (submit/r2/steps 와 submit/r2/steps/before_tree가 있어야 한다)
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); S="$HERE/submit/r2/steps2"; OUT="$HERE/logs/$NAME"
declare -A TREE=( [V3e]="$S/before_tree" [S1]="$S/S1_map_boundary/tree" [S1b]="$S/S1b_agent_live_type/tree"
  [S2]="$HERE/submit/S2_gate_resume_start/tree" [S2b]="$HERE/submit/r2/S2b_R1_stop_not_downgraded/tree"
  [S2c]="$HERE/submit/r2/S2c_R2_fresh_stationary/tree" [S2all]="$HERE/submit/r2/S2all_merged/tree" )
for k in "${!TREE[@]}"; do [ -d "${TREE[$k]}/candidate" ] || { echo "트리 없음: $k ${TREE[$k]}" >&2; exit 2; }; done
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2
START=$SECONDS; N=0
NODE_DIR=$(dirname "$(command -v node)")
hashes() { for k in $(printf '%s\n' "${!TREE[@]}" | sort); do
    (cd "${TREE[$k]}" && find . -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/hash_${k}_$1.sha256"; done; }
finish() { hashes end; local changed=0; for k in "${!TREE[@]}"; do cmp -s "$OUT/hash_${k}_start.sha256" "$OUT/hash_${k}_end.sha256" || { echo "HASH_CHANGED $k" >> "$OUT/summary.txt"; changed=1; }; done
  [ $changed = 0 ] && echo "HASHES_UNCHANGED" >> "$OUT/summary.txt"; echo "$1 $(date +%T) elapsed=$((SECONDS-START))s steps=$N" >> "$OUT/summary.txt"; cat "$OUT/summary.txt"; }
iso() { env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH="$NODE_DIR:/usr/bin:/bin" LANG=C.UTF-8 \
  nice -n 19 ionice -c3 taskset -c 0-1 timeout --kill-after=5 90 unshare -rnm bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && $1" 9>&-; }
# judge <pass|gapfail|anyfail> <rc> <log>
judge() { python3 -I -B - "$1" "$2" "$3" <<'PY'
import re, sys
expect, rc, text = sys.argv[1], int(sys.argv[2]), open(sys.argv[3], errors='replace').read()
broken = re.search(r'ImportError|ModuleNotFoundError|SyntaxError|No module named', text)
if expect == 'pass':
    ok = rc == 0
elif expect == 'anyfail':                      # 수정 전: 단언 실패가 있어야 하고 가져오기 오류는 근거가 아니다
    ok = rc not in (0, 124, 137) and 'AssertionError' in text and not broken
else:                                          # gapfail: Gap은 모두 FAIL(단언), Control은 모두 ok, ERROR 없음
    rows = re.findall(r'^test_\S+ \(([\w.]+)\)[^\n]*\.\.\. (ok|FAIL|ERROR|skipped.*)$', text, re.M)
    gap = [r for c, r in rows if 'Gap' in c]; control = [r for c, r in rows if 'Control' in c]
    ok = (rc == 1 and not broken and gap and control and all(r == 'FAIL' for r in gap) and all(r == 'ok' for r in control)
          and len(gap) + len(control) == len(rows))
    print('gap=%d fail=%d control=%d ok=%d' % (len(gap), gap.count('FAIL'), len(control), control.count('ok')))
sys.exit(0 if ok else 1)
PY
}
step() { local label=$1 expect=$2 cmd=$3; N=$((N+1)); local log="$OUT/$(printf %02d $N)_$label.log"
  if [ $((SECONDS-START)) -gt 280 ]; then echo "$label NOT_RUN 시간 상한" >> "$OUT/summary.txt"; finish STOPPED_TIME; exit 1; fi
  iso "$cmd" > "$log" 2>&1; local rc=$? note
  if note=$(judge "$expect" $rc "$log"); then echo "$label expect=$expect rc=$rc OK $note" >> "$OUT/summary.txt"
  else echo "$label expect=$expect rc=$rc UNEXPECTED $note" >> "$OUT/summary.txt"; finish STOPPED; exit 1; fi; }
py() { echo "cd '${TREE[$1]}' && D5_TREE='${TREE[$1]}/candidate' webtests/run.sh candidate/fleet_control $2"; }
gate() { echo "cd '${TREE[$1]}' && python3 -s -B tests/$2.py"; }
hashes start
{ date; uptime; echo "NOT_RUN(이 묶음의 조건 밖): tests/test_depth_start.py tests/test_adapter_reconcile.py(rclpy 필요), 런타임 전부"; } > "$OUT/summary.txt"
step V3e_gate_unit pass "$(gate V3e test_d5_unit)"
step V3e_sp1 pass "$(gate V3e test_sp1)"
step S1_new pass "$(py S1 '-v test_d8_s1_map_boundary test_d8_boundaries.Unverified test_d8_s1_repro')"
for m in test_d5_web_contract test_d5_followup test_d5_v2_cancel test_d5_v2_guide test_d5_v2_map test_d5_proposal_merged test_d5_v2_mapping_chain probe_recancel test_d5_v3_evidence test_d5_v3_profile; do
  step "S1_$m" pass "$(py S1 $m)"; done
step S1_gate_unit pass "$(gate S1 test_d5_unit)"
step S1_sp1 pass "$(gate S1 test_sp1)"
for t in test_d5_ops_panel test_d5_v3_ui; do step "S1_$t" pass "cd '${TREE[S1]}' && node webtests/$t.cjs candidate/fleet_control/server/fleet_server/static"; done
step V3e_s1_repro gapfail "$(py V3e '-v test_d8_s1_repro')"
step S1b_new pass "$(py S1b '-v test_d8_s1b_agent_live test_d8_heartbeat')"
for m in test_d5_proposal_merged test_d5_v2_mapping_chain test_d8_s1_map_boundary; do step "S1b_$m" pass "$(py S1b $m)"; done
step V3e_s1b_before anyfail "$(py V3e '-v test_d8_s1b_agent_live')"
T2="$HERE/submit/S2_gate_resume_start/test_s2_gate_resume_start.py"; T2b="$HERE/submit/r2/S2b_R1_stop_not_downgraded/test_s2b.py"; T2c="$HERE/submit/r2/S2c_R2_fresh_stationary/test_s2c.py"
run_t() { echo "python3 -s -B '$1' '${TREE[$2]}'"; }
step V3e_s2_before anyfail "$(run_t "$T2" V3e)"
step S2_after pass "$(run_t "$T2" S2)"
step V3e_s2b_before gapfail "$(run_t "$T2b" V3e)"
step S2b_after pass "$(run_t "$T2b" S2b)"
step V3e_s2c_before gapfail "$(run_t "$T2c" V3e)"
step S2c_after pass "$(run_t "$T2c" S2c)"
for k in S2 S2b S2c S2all; do step "${k}_gate_unit" pass "$(gate $k test_d5_unit)"; step "${k}_sp1" pass "$(gate $k test_sp1)"; done
for t in "$T2" "$T2b" "$T2c"; do step "S2all_$(basename "$t" .py)" pass "$(run_t "$t" S2all)"; done
finish DONE
