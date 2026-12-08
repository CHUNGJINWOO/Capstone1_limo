#!/usr/bin/env bash
# 가상망 지연 재생 1회. 사용: run_wifi_replay.sh <run_id> <plan 파일> [추가 환경 KEY=VAL ...]
set -u
D=$(cd "$(dirname "$0")" && pwd); R=$1 PLAN=$2; shift 2
cd "$D/.." || exit 2
env D5_LINKOBS_S="${OBS_S:-200}" D5_LINKPLAN="$(cat "$PLAN")" D5_CLOCK_REPROVE=10 D5_SEC=1 D5_RUN_LIMIT_S=480 "$@" bash tests/vnet/run_vnet.sh "$R" linkobs "delay 1ms" d5
