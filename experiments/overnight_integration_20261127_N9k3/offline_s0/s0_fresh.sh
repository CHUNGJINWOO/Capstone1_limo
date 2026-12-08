#!/usr/bin/env bash
# 이전 run 을 내리고 새 run 을 올려 준비될 때까지 기다린다(Gate 기동 래치면 최대 3회 새 run). 사용: s0_fresh.sh <run 이름> [s0_up 옵션...]
cd "$(dirname "$0")"
for r in runs/*/; do [ -f "$r/pgids" ] && [ ! -f "$r/down_leftover_after_sigint.txt" ] && python3 s0_down.py "$r" >/dev/null; done
for i in 1 2 3; do
  RUN=runs/$1_t$i; python3 s0_up.py "$RUN" "${@:2}" >/dev/null || exit 2
  if python3 s0_wait_ready.py "$RUN"; then echo "$RUN"; exit 0; fi
  echo "startup failed in $RUN" >&2; python3 s0_down.py "$RUN" >/dev/null
done
exit 3
