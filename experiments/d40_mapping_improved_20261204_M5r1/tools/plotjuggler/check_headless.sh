#!/usr/bin/env bash
# 격리 이름공간에서 PlotJuggler 를 vnc 플랫폼으로 띄워 화면을 찍는다. 사용: check_headless.sh <timeline.py 결과 폴더|bag> <새 결과 폴더> [x,y | ctrl+글자]…
set -eo pipefail
H="$(cd "$(dirname "$0")" && pwd)"; IN="$1"; OUT="$2"; shift 2
[ ! -e "$OUT" ] || { echo 이미 있음 >&2; exit 2; }; mkdir -p "$OUT/home"; OUT="$(realpath "$OUT")"
[ "$IN" = bag ] || IN="$(realpath "$IN")"
unshare -rn bash -c '
  ip link set lo up
  H="$0"; IN="$1"; OUT="$2"; shift 2
  PJ_SIZE="${PJ_SIZE:-2400x1500}" HOME="$OUT/home" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=96 QT_QPA_PLATFORM="vnc:size=$PJ_SIZE:port=5977" setsid "$H/open.sh" "$IN" > "$OUT/pj.log" 2>&1 & P=$!
  sleep 12
  python3 -s -B "$H/vnc_shot.py" 5977 "$OUT/screen.png" "$@" || echo SHOT_FAIL
  kill -TERM -- -$P 2>/dev/null; sleep 2; kill -KILL -- -$P 2>/dev/null; true
' "$H" "$IN" "$OUT" "$@"
[ -s "$OUT/screen.png" ]
