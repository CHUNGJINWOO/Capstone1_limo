#!/usr/bin/env bash
# Codex P1 후보의 필수 Gazebo 시험(SIMULATION). 웹 시험이 끝나고 자원을 확인한 뒤, 공용 잠금으로 감싸 저장소 루트에서 실행한다:
#   flock -n /tmp/d5-testbench-$(id -u).lock bash experiments/d5_p1_gz_20261129_J2w6/tools/run_p1.sh [단계 이름...]
# 단계(기본: 아래 순서 전체): m0 m1 navA navD navB navC faultC faultD
#   m0/m1 = 같은 설정의 탐색 맵핑에서 기존 Frontier / 후보 Frontier. nav* = 같은 저장 지도·O6에서 위치추정 조합 A–D. fault* = 장애·무재개.
# 각 단계는 한 번만 실행한다(자동 재시도 없음). 전체 시한을 넘기면 남은 단계는 NOT_RUN. 격리 namespace·소켓이 안 되면 우회하지 않고
# BLOCKED로 남기고 끝낸다. 실행기는 기존 tests/gazebo/run_gazebo_secwd.sh(이 폴더의 사본)다.
set -u
EXP=$(cd "$(dirname "$0")/.." && pwd)
STAMP=$(date +%H%M%S)
LOG="$EXP/logs/p1_$(date +%Y%m%d)_$STAMP"
mkdir "$LOG" || exit 2
BUDGET_S=${P1_BUDGET_S:-2700}          # 45분
START=$(date +%s)
PLAN=("$@"); [ ${#PLAN[@]} -eq 0 ] && PLAN=(m0 m1 navA navD navB navC faultC faultD)
SUM="$LOG/summary.txt"
say() { echo "$(date +%H:%M:%S) $*" | tee -a "$SUM"; }

# 격리 가능 여부를 먼저 확인한다(user·net·mount namespace, loopback).
if ! unshare -rnm bash -c 'ip link set lo up && mount -t tmpfs -o size=1m tmpfs /dev/shm' > "$LOG/preflight.log" 2>&1; then
  say "BLOCKED: isolated namespace unavailable (see preflight.log)"; exit 4
fi
{ date; uptime; free -m; df -h "$EXP" | tail -1; nvidia-smi --query-gpu=utilization.gpu,memory.used --format=csv 2>&1 | head -3; } > "$LOG/load_start.txt"
( cd "$EXP" && find candidate tests security tools p1 -type f ! -path '*/runs/*' ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum ) > "$LOG/inputs.sha256"

map_source() { local r; for r in "$EXP"/runs/p1-m1-*"$STAMP" "$EXP"/runs/p1-m0-*"$STAMP" ${P1_MAP_FROM:-}; do
    [ -f "$r/saved_map.json" ] && [ -f "$r/maps/d5_final_map.pgm" ] && { echo "$r"; return 0; }; done; return 1; }

run_stage() {   # run_stage <단계>
  local name=$1 rid="p1-$1-$STAMP" stages map="" rc
  local envs=()
  case "$name" in
    m0) rid="p1-m0-base-$STAMP"; stages=map ;;
    m1) rid="p1-m1-frontier-$STAMP"; stages=map; envs=("D5_P1_FRONTIER_EXECUTABLE=$EXP/p1/bin/explore") ;;
    navA|navB|navC|navD|faultC|faultD)
      stages=${name%?}; local profile=${name: -1}
      map=$(map_source) || { say "$name NOT_RUN: no saved map from this session"; return; }
      while IFS= read -r line; do envs+=("$line"); done < <(python3 -s -B "$EXP/p1/localization/profiles.py" "$profile" --nav-profile o6 \
        | python3 -I -c 'import shlex,sys; [print(shlex.split(l)[1]) for l in sys.stdin if l.startswith("export ")]')
      [ ${#envs[@]} -eq 4 ] || { say "$name NOT_RUN: profile environment incomplete"; return; }
      envs+=("D5_MAP_FROM=$map") ;;
    *) say "$name NOT_RUN: unknown stage"; return ;;
  esac
  say "$name START run=$rid ${map:+map_from=$(basename "$map")} env=${envs[*]:-default}"
  ( cd "$EXP" && env "D5_STAGES=$stages" "${envs[@]}" timeout --signal=INT --kill-after=40 600 bash tests/gazebo/run_gazebo_secwd.sh "$rid" ) > "$LOG/$name.console.log" 2>&1
  rc=$?
  say "$name END rc=$rc $(grep -h -o 'LEAK_CHECK=[0-9] rc=[0-9]*' "$EXP/runs/$rid/runner.log" 2>/dev/null | tail -1)"
  { date; uptime; } >> "$LOG/load_stages.txt"
  python3 -I - "$EXP/runs/$rid" "$name" <<'PY' | tee -a "$SUM"
import glob, json, sys
run, name = sys.argv[1], sys.argv[2]
files = sorted(glob.glob(run + '/result*.json'))
if not files:
    print(f'  {name}: NO_RESULT_FILE (not a PASS)')
for f in files:
    d = json.load(open(f))
    failed = [c['name'] for c in d.get('checks', []) if c.get('status') != 'PASS']
    print(f"  {name}: {d.get('scenario')} {d.get('summary')} failed={failed}")
PY
  # 이 실행의 표식(D5_RUN)을 가진 프로세스가 남았으면 기록하고 그것만 종료한다.
  local left=""
  for e in /proc/[0-9]*/environ; do p=${e%/environ}; p=${p#/proc/}
    { tr '\0' '\n' < "$e"; } 2>/dev/null | grep -qx "D5_RUN=$rid" && left="$left $p"; done
  if [ -n "$left" ]; then say "$name leftover:$left (terminating own run processes)"; kill $left 2>/dev/null; sleep 3; kill -9 $left 2>/dev/null; fi
}

for stage in "${PLAN[@]}"; do
  if [ $(( $(date +%s) - START )) -ge "$BUDGET_S" ]; then say "$stage NOT_RUN: time budget ${BUDGET_S}s exceeded"; continue; fi
  run_stage "$stage"
  if grep -qiE 'operation not permitted|EPERM' "$LOG/$stage.console.log" 2>/dev/null && ! ls "$EXP"/runs/p1-*"$STAMP"/result*.json >/dev/null 2>&1; then
    say "BLOCKED: sandbox refused a required operation (see $stage.console.log); remaining stages not run"; break
  fi
done
{ date; uptime; free -m; } > "$LOG/load_end.txt"
say "DONE elapsed=$(( $(date +%s) - START ))s log=$LOG"
