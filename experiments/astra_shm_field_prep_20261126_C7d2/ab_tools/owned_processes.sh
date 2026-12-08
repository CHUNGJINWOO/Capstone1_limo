#!/usr/bin/env bash
# setsid로 생성한 현재 시험의 자식 세션만 정리한다.
declare -a OWNED_NAMES=() OWNED_PIDS=() OWNED_STARTS=() OWNED_SIGNALS=()
OWNED_FAILURE=0
owned_start() {
  local name=$1 signal=$2
  shift 2
  setsid "$@" &
  OWNED_LAST_PID=$!
  local start=''
  for _ in $(seq 1 50); do
    if [ -r "/proc/$OWNED_LAST_PID/stat" ]; then
      start=$(awk '{print $22}' "/proc/$OWNED_LAST_PID/stat" 2>/dev/null || true)
      [ -n "$start" ] && break
    fi
    sleep 0.02
  done
  if [ -z "$start" ]; then echo "등록 실패: $name $OWNED_LAST_PID" >&2; return 1; fi
  OWNED_NAMES+=("$name"); OWNED_PIDS+=("$OWNED_LAST_PID"); OWNED_STARTS+=("$start"); OWNED_SIGNALS+=("$signal")
  for _ in $(seq 1 50); do
    owned_active "$OWNED_LAST_PID" && return 0
    sleep 0.02
  done
  echo "시험 세션 생성 실패: $name $OWNED_LAST_PID" >&2
  return 1
}
owned_active() {
  local pgid=$1
  ps -u "$(id -u)" -o pgid=,sid=,stat= | awk -v n="$pgid" '$1==n && $2==n && $3 !~ /^Z/ {found=1} END {exit !found}'
}
owned_signal() {
  local pid=$1 start=$2 sig=$3 observed=''
  if [ -r "/proc/$pid/stat" ]; then
    observed=$(awk '{print $22}' "/proc/$pid/stat" 2>/dev/null || true)
    if [ "$observed" != "$start" ]; then echo "PID 재사용으로 신호 보류: $pid" >&2; OWNED_FAILURE=1; return 1; fi
  fi
  if owned_active "$pid"; then kill -"$sig" -- -"$pid" 2>/dev/null || true; fi
}
owned_cleanup() {
  local log=$1 timeout_ticks=${2:-50} i stage pid
  trap '' INT TERM HUP
  for i in "${!OWNED_PIDS[@]}"; do owned_signal "${OWNED_PIDS[$i]}" "${OWNED_STARTS[$i]}" "${OWNED_SIGNALS[$i]}" || true; done
  for stage in TERM KILL; do
    for _ in $(seq 1 "$timeout_ticks"); do
      local remaining=0
      for pid in "${OWNED_PIDS[@]}"; do owned_active "$pid" && remaining=$((remaining+1)); done
      [ "$remaining" -eq 0 ] && break
      sleep 0.1
    done
    for i in "${!OWNED_PIDS[@]}"; do
      pid=${OWNED_PIDS[$i]}
      if owned_active "$pid"; then
        echo "${OWNED_NAMES[$i]} pid=$pid 신호=$stage" >> "$log"
        [ "$stage" = KILL ] && OWNED_FAILURE=1
        owned_signal "$pid" "${OWNED_STARTS[$i]}" "$stage" || true
      fi
    done
  done
  for _ in $(seq 1 "$timeout_ticks"); do
    local remaining=0
    for pid in "${OWNED_PIDS[@]}"; do owned_active "$pid" && remaining=$((remaining+1)); done
    [ "$remaining" -eq 0 ] && break
    sleep 0.1
  done
  for i in "${!OWNED_PIDS[@]}"; do
    pid=${OWNED_PIDS[$i]}
    if owned_active "$pid"; then echo "잔류 ${OWNED_NAMES[$i]} pid=$pid" >> "$log"; OWNED_FAILURE=1; continue; fi
    wait "$pid" 2>/dev/null
    local wait_exit=$?
    echo "${OWNED_NAMES[$i]} pid=$pid 종료=$wait_exit" >> "$log"
    if [ "${OWNED_NAMES[$i]}" = launch ] || [ "${OWNED_NAMES[$i]}" = cpp ]; then
      echo "$wait_exit" > "${log%/*}/${OWNED_NAMES[$i]}_exit.txt"
    fi
  done
  return "$OWNED_FAILURE"
}
