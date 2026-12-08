#!/usr/bin/env bash
# 실제 Gate를 최소 launch 아래에서 띄우고, 시험 스크립트와 같은 방식(setsid + 프로세스 그룹 SIGINT)으로 내린다. ROS 런타임 → 공용 잠금 아래에서만.
# 사용: repro_launch_gate.sh <새 출력 폴더> <횟수> <goal_gate_node.py> [group|launch_only] [strace:0|1] [extra 수]
#   group       : kill -INT -- -<launch pgid>  (local_side.sh:48과 같음 → 자식은 그룹 신호 + launch 재전송을 받을 수 있다)
#   launch_only : kill -INT <launch pid>       (자식은 launch가 보내는 SIGINT만 받는다) — 이중 신호와 종료 순서를 분리하는 대조
# 기록: <out>/t<번호>/{launch.out, ros/…/launch.log, strace.*}, <out>/summary.tsv (시도, 방식, gate rc, 두 번째 신호 전송 여부, 첫 신호→전송[ms], 전송→종료[ms])
set -u
OUT="$1"; N="$2"; GATE="$(readlink -f "$3")"; HOW="${4:-group}"; ST="${5:-0}"; EXTRA="${6:-0}"
HERE="$(cd "$(dirname "$0")" && pwd)"
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }
mkdir -p "$OUT"; OUT="$(readlink -f "$OUT")"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${D5_REPRO_DOMAIN:-197}" ROS_SECURITY_ENABLE=false PYTHONUNBUFFERED=1
printf 'trial\thow\tgate_rc\tsecond_sent\tfirst_to_second_ms\tsecond_to_exit_ms\tsignal_to_exit_ms\n' > "$OUT/summary.tsv"
for i in $(seq 1 "$N"); do
  T="$OUT/t$(printf %03d "$i")"; mkdir -p "$T"
  PFX=""; [ "$ST" = 1 ] && PFX="strace -f -tt -e trace=rt_sigaction,kill,tgkill,exit_group,exit -o $T/strace.txt"
  ARGS=("gate:=$GATE" "dir:=$T" "extra:=$EXTRA"); [ -n "$PFX" ] && ARGS+=("prefix:=$PFX")
  ROS_LOG_DIR="$T/ros" setsid ros2 launch "$HERE/mini_gate.launch.py" "${ARGS[@]}" > "$T/launch.out" 2>&1 &
  L=$!
  sleep "${D5_READY_S:-5}"
  date +%s.%N > "$T/t_signal"
  if [ "$HOW" = group ]; then kill -INT -- -"$L"; else kill -INT "$L"; fi
  for k in $(seq 1 100); do kill -0 "$L" 2>/dev/null || break; sleep 0.1; done
  kill -0 "$L" 2>/dev/null && { echo "FORCED_KILL" >> "$T/launch.out"; kill -KILL -- -"$L"; }
  wait "$L" 2>/dev/null
  python3 -I - "$T" "$i" "$HOW" >> "$OUT/summary.tsv" <<'PY'
import glob, re, sys
t, i, how = sys.argv[1:]
t0 = float(open(t + '/t_signal').read())
sent = end = rc = None
for f in glob.glob(t + '/ros/*/launch.log'):
    for l in open(f, errors='replace'):
        m = re.match(r'(\d+\.\d+) ', l)
        if not m:
            continue
        ts = float(m.group(1))
        if "sending signal 'SIGINT' to process[python3-1]" in l or "sending signal 'SIGINT' to process[strace-1]" in l:
            sent = ts
        m2 = re.search(r'\[(?:python3|strace)-1\]: process has (finished cleanly|died) \[pid \d+(?:, exit code (-?\d+))?', l)
        if m2:
            end, rc = ts, ('0' if m2.group(1).startswith('fin') else m2.group(2))
ms = lambda a, b: '' if a is None or b is None else '%.1f' % ((b - a) * 1000)
print('\t'.join([i, how, str(rc), '1' if sent else '0', ms(t0, sent), ms(sent, end), ms(t0, end)]))
PY
done
column -t -s$'\t' "$OUT/summary.tsv" | tail -n +2 | awk '{print $2, "rc="$3, "second_sent="$4}' | sort | uniq -c
