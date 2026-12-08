#!/usr/bin/env bash
# 한 건을 공용 시험 잠금(배타) 안에서 실행. 사용: locked.sh <이름> <제한시간 s> <명령...>   콘솔: runs/<이름>.console (덮어쓰지 않음)
set -u
cd "$(dirname "$0")/.."
NAME="$1"; T="$2"; shift 2
LOG="runs/$NAME.console"; [ ! -e "$LOG" ] || { echo "이미 있음: $LOG" >&2; exit 2; }
exec flock -w 1800 -E 99 "/tmp/d5-testbench-$(id -u).lock" bash -c 'echo "lock_start=$(date -Is)"; PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 timeout -k 10 "$0" "$@"; rc=$?; echo "lock_end=$(date -Is) rc=$rc"; exit $rc' "$T" "$@" > "$LOG" 2>&1
