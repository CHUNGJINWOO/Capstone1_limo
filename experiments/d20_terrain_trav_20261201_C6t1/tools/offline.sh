#!/usr/bin/env bash
# 오프라인 계산 한 건(시험 잠금 없음, 낮은 우선순위, CPU 0-7). Claude-03 안내(12-01 06:39): 오프라인 계산은 제한 없음.
# 시간 측정(bench)은 여기서 하지 않는다. 사용: offline.sh <이름> <제한시간 s> <명령...>   콘솔: runs/<이름>.console (덮어쓰지 않음)
set -u
cd "$(dirname "$0")/.."
NAME="$1"; T="$2"; shift 2
LOG="runs/$NAME.console"; [ ! -e "$LOG" ] || { echo "이미 있음: $LOG" >&2; exit 2; }
{ echo "start=$(date -Is) (no lock)"; PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 nice -n 15 taskset -c 0-7 timeout -k 10 "$T" "$@"; rc=$?; echo "end=$(date -Is) rc=$rc"; } > "$LOG" 2>&1
exit $rc
