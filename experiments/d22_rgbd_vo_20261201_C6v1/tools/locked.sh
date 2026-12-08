#!/usr/bin/env bash
# 시간 측정 한 건을 공용 시험 잠금 안에서. 사용: locked.sh <이름> <제한시간 s> <명령...>
set -u
cd "$(dirname "$0")/.."
NAME="$1"; T="$2"; shift 2
LOG="runs/$NAME.console"; [ ! -e "$LOG" ] || { echo "이미 있음: $LOG" >&2; exit 2; }
exec flock -w 1800 -E 99 "/tmp/d5-testbench-$(id -u).lock" bash -c 'echo "lock_start=$(date -Is)"; PYTHONDONTWRITEBYTECODE=1 timeout -k 10 "$0" "$@"; rc=$?; echo "lock_end=$(date -Is) rc=$rc"; exit $rc' "$T" "$@" > "$LOG" 2>&1
