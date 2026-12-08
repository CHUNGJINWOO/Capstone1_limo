#!/usr/bin/env bash
# [D8 핵심 단위시험] S1·S37·V·G(S2all)와 수정 전 재현. ROS·DDS 없음(rclpy가 필요한 test_depth_start·test_adapter_reconcile은 NOT_RUN).
# 판정: pass = 시험이 1개 이상 실행되고 실패·오류·건너뜀이 없음. repro = 수정 전 트리에서 AssertionError로 재현(가져오기 오류·TIMEOUT은 근거 아님).
# 입력 해시는 시작할 때 한 번 남긴다. 공용 잠금, 전체 290 s 상한, PID namespace로 자식 정리. 첫 예상 밖 결과에서 멈춘다.
# 사용: tools/run_core.sh <submit/r3> <새 실행 이름>
set -u
R=$(cd "${1:?submit 폴더}" && pwd); NAME=${2:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); OUT="$HERE/logs/$NAME"
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2
START=$SECONDS; NODE_DIR=$(dirname "$(command -v node)")
(cd "$R" && find . -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/inputs.sha256"
sha256sum "$0" >> "$OUT/inputs.sha256"
{ date; echo "NOT_RUN: test_depth_start, test_adapter_reconcile(rclpy 필요), ROS 런타임·Gazebo·RMF·브라우저·실제 게이트 노드"; } > "$OUT/summary.txt"
end() { echo "$1 $(date +%T) elapsed=$((SECONDS-START))s" >> "$OUT/summary.txt"; cat "$OUT/summary.txt"; }
step() { # step <pass|repro> <이름> <트리> <명령>
  local expect=$1 name=$2 tree=$3 cmd=$4 left=$((290-(SECONDS-START))) log="$OUT/$2.log"
  [ $left -gt 5 ] || { echo "$name NOT_RUN 시간 상한" >> "$OUT/summary.txt"; end FAILED_TIME; exit 1; }
  env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH="$NODE_DIR:/usr/bin:/bin" LANG=C.UTF-8 D5_TREE="$R/$tree/tree/candidate" \
    nice -n 19 taskset -c 0-1 timeout --kill-after=5 $((left<90?left:90)) unshare -rnmpf --mount-proc \
    bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && cd '$R/$tree/tree' && $cmd" > "$log" 2>&1 9>&-
  local rc=$? verdict
  verdict=$(python3 -I -B - "$expect" "$rc" "$log" <<'PY'
import re, sys
expect, rc, text = sys.argv[1], int(sys.argv[2]), open(sys.argv[3], errors='replace').read()
ran = sum(map(int, re.findall(r'^Ran (\d+) tests?', text, re.M))) + sum(map(int, re.findall(r'^Ran (\d+), failed', text, re.M))) \
    + sum(map(int, re.findall(r'^(\d+)/\d+ passed', text, re.M)))
bad = re.search(r'ImportError|ModuleNotFoundError|SyntaxError|No module named', text)
skipped = re.search(r'skipped=\d|\.\.\. skipped|expected failures=|unexpected successes=', text)
if expect == 'pass':
    ok = rc == 0 and ran > 0 and not skipped and not re.search(r'^FAILED|^FAIL |failed [1-9]', text, re.M)
else:
    ok = rc == 1 and ran > 0 and not bad and bool(re.search(r'^AssertionError', text, re.M))
print(('OK' if ok else 'UNEXPECTED') + ' ran=%d' % ran)
sys.exit(0 if ok else 1)
PY
  ) && { echo "$name expect=$expect rc=$rc $verdict" >> "$OUT/summary.txt"; return 0; }
  echo "$name expect=$expect rc=$rc $verdict" >> "$OUT/summary.txt"; end FAILED; exit 1
}
py() { echo "webtests/run.sh candidate/fleet_control $1"; }
js() { echo "node webtests/$1 candidate/fleet_control/server/fleet_server/static"; }
WEB="test_d5_web_contract test_d5_followup test_d5_v2_cancel test_d5_v2_guide test_d5_v2_map test_d5_proposal_merged test_d5_v2_mapping_chain test_d5_v3_evidence test_d5_v3_profile test_d8_heartbeat"
# 게이트(S2all)
step repro G_before before "python3 -s -B '$R/G/test_s2all.py' '$R/before/tree' Gap NodeGap"
step pass G_before_control before "python3 -s -B '$R/G/test_s2all.py' '$R/before/tree' Control NodeControl"
step pass G_after G "python3 -s -B '$R/G/test_s2all.py' '$R/G/tree'"
step pass G_gate_unit G "python3 -s -B tests/test_d5_unit.py"
step pass G_sp1 G "python3 -s -B tests/test_sp1.py"
# S1
step repro S1_repro_before before "$(py '-v test_d8_s1_repro')"
step pass S1_new S1 "$(py '-v test_d8_s1_repro test_d8_s1_map_boundary test_d8_s1_mission_types test_d8_boundaries.Unverified')"
for m in $WEB; do step pass "S1_$m" S1 "$(py $m)"; done
# S3~S7 누적
step repro S3_repro_before before "$(py '-v test_d8_s3_repro')"
step pass S37_new S37 "$(py '-v test_d8_s3_repro test_d8_boundaries test_d8_s1b_agent_live test_d8_s1_map_boundary test_d8_s1_mission_types')"
for m in $WEB; do step pass "S37_$m" S37 "$(py $m)"; done
for t in test_d8_ui.cjs test_d5_v3_ui_status.cjs test_d5_ops_panel.cjs test_d5_v3_ui.cjs; do step pass "S37_${t%.cjs}" S37 "$(js $t)"; done
# 방문자 취소
step repro V_before before "$(py '-v test_d8_visitor_cancel')"
step pass V_after V "$(py '-v test_d8_visitor_cancel test_d5_v2_guide')"
end DONE
