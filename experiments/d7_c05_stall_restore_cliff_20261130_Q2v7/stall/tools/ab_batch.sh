#!/usr/bin/env bash
# [Claude-05] A/B 묶음 실행기: 공용 flock을 **직접** 잡고, 실행마다 새 격리 namespace(user+net+mount+PID)에서 ab_one_run.sh를 돌린다.
# 사용: ab_batch.sh <새 묶음 id> <기록 시간 s> <단계...>     예: ab_batch.sh ab1 180 A B B A A B
# 바깥에서 flock으로 감싸지 않는다(잠금 중이면 rc 75, 시험 횟수에 넣지 않음). 분석은 하지 않는다(잠금 반환 뒤 따로).
set -u
BID="${1:?}"; DUR="${2:?}"; shift 2
HERE="$(cd "$(dirname "$0")/.." && pwd)"; OUT="$HERE/runs/$BID"
[ ! -e "$OUT" ] || { echo "이미 있음: $OUT" >&2; exit 3; }
exec 9> "/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo '다른 시험이 잠금 보유 — 시작하지 않음' >&2; exit 75; }
mkdir -p "$OUT"; { echo "batch=$BID stages=$* dur=$DUR start=$(date -Is)"; cat /proc/loadavg; nproc; echo "host_shm_fastrtps_before=$(ls /dev/shm | grep -c fastrtps)"; } > "$OUT/batch.txt"
ps -eo pid,etimes,cmd | grep -E "[i]gn gazebo|[g]zserver|[r]os2 launch|[v]run|[r]un_vnet" >> "$OUT/batch.txt"
i=0
for S in "$@"; do
  i=$((i+1)); RUN="$OUT/r${i}_$S"
  echo "run $i stage $S start $(date -Is)" | tee -a "$OUT/batch.txt"
  timeout --kill-after=15 $((DUR + 120)) unshare -rnmpf --mount-proc --kill-child bash -c \
    'mount -t tmpfs -o size=2g tmpfs /dev/shm && ip link set lo up && D5_ISOLATED=1 exec bash "$0" "$1" "$2" "$3"' \
    "$HERE/tools/ab_one_run.sh" "$S" "$RUN" "$DUR" 9>&- > "$OUT/r${i}_$S.console.log" 2>&1
  echo "run $i stage $S rc=$? end $(date -Is)" | tee -a "$OUT/batch.txt"
  sleep 3
done
ps -eo pid,etimes,cmd | grep -E "[i]gn gazebo|[r]os2 launch|[d]7c05" >> "$OUT/batch.txt"
echo "end=$(date -Is)" >> "$OUT/batch.txt"
echo "host_shm_fastrtps_after=$(ls /dev/shm | grep -c fastrtps)" >> "$OUT/batch.txt"   # 세기만 하고 지우지 않는다
echo "BATCH_DONE $OUT"
