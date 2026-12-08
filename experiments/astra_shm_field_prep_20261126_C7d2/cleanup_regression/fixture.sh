#!/usr/bin/env bash
set -u
source "$1/ab_tools/owned_processes.sh"
out=$2; mode=$3
trap 'owned_cleanup "$out/cleanup.log" 10; r=$?; echo "$r" > "$out/cleanup_rc"' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# 자식이 background에서 SIGINT를 무시하는 상황과 하위 프로세스를 재현한다.
owned_start journal TERM bash -c 'trap "" INT; sleep 120 & wait' || exit 4
owned_start launch INT bash -c 'trap "exit 0" INT TERM; sleep 120 & wait' || exit 4
owned_start observer INT bash -c 'trap "exit 0" INT TERM; sleep 120 & wait' || exit 4
if [ "$mode" = stubborn ]; then
  owned_start stubborn TERM bash -c 'trap "" INT TERM; sleep 120 & wait' || exit 4
fi
printf '%s\n' "${OWNED_PIDS[@]}" > "$out/owned_pids"
for n in $(seq 1 50); do
  ready=1
  for p in "${OWNED_PIDS[@]}"; do owned_active "$p" || ready=0; done
  [ "$ready" -eq 1 ] && break
  sleep 0.1
done
[ "$ready" -eq 1 ] || exit 5
echo 준비 > "$out/ready"
case "$mode" in normal|stubborn) exit 0;; error) exit 42;; signal) while :; do sleep 0.1; done;; esac
