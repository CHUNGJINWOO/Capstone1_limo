#!/usr/bin/env bash
# [Claude-05 A3] 단계 1개 실행(SIMULATION). 사용: run_a3_stage.sh <run_id> <frontier: p1|stock> "<단계들>" [한도초]
# 공용 flock은 run_a3.sh → tools/guarded.sh가 실행마다 잡는다(잠겨 있으면 75로 끝나고 시작하지 않는다). 삭제·이름변경 없음.
set -u
EXP=$(cd "$(dirname "$0")/.." && pwd)
RID="${1:?run_id}"; FR="${2:?p1|stock}"; STAGES="${3:?stages}"; LIMIT="${4:-720}"
LOG="$EXP/logs/$RID"; mkdir "$LOG" || exit 2
{ date -Is; uptime; free -m; df -h "$EXP" | tail -1; nvidia-smi --query-gpu=utilization.gpu,memory.used --format=csv 2>&1 | head -3
  ps -eo pid,pcpu,args --sort=-pcpu | head -8; } > "$LOG/load_start.txt"
( cd "$EXP" && find candidate tests security tools frontier_p1 -type f ! -path '*/runs/*' ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum ) > "$LOG/inputs.sha256"
START=$(date +%s)
( cd "$EXP" && D5_FRONTIER="$FR" D5_STAGES="$STAGES" D5_RUN_LIMIT_S="$LIMIT" timeout --signal=INT --kill-after=40 $((LIMIT + 60)) bash tests/gazebo/run_a3.sh "$RID" ) > "$LOG/console.log" 2>&1
RC=$?
{ date -Is; uptime; } > "$LOG/load_end.txt"
echo "RUN=$RID rc=$RC elapsed=$(( $(date +%s) - START ))s $(grep -h -o 'LEAK_CHECK=[0-9] rc=[0-9]*' "$EXP/runs/$RID/runner.log" 2>/dev/null | tail -1)" | tee "$LOG/summary.txt"
python3 -I - "$EXP/runs/$RID" <<'PY' | tee -a "$LOG/summary.txt"
import glob, json, sys
run = sys.argv[1]
files = sorted(glob.glob(run + '/result_*.json'))
if not files:
    print('NO_RESULT_FILE (not a PASS)')
for f in files:
    d = json.load(open(f))
    failed = [c['name'] for c in d.get('checks', []) if c.get('status') != 'PASS']
    print(d.get('scenario'), d.get('summary'), 'failed=', failed)
PY
left=""
for e in /proc/[0-9]*/environ; do p=${e%/environ}; p=${p#/proc/}; { tr '\0' '\n' < "$e"; } 2>/dev/null | grep -qx "D5_RUN=$RID" && left="$left $p"; done
echo "leftover_pids=[$left]" | tee -a "$LOG/summary.txt"
exit $RC
