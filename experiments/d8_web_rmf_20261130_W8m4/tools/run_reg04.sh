#!/usr/bin/env bash
# [reg04] 통합본 V5의 복사본으로 전체 회귀를 한 번 실행한다(V5·V3e는 읽기만, 추가 패치 없음). Fleet 시험 전 파일 + webtests(py·node).
# 공용 잠금, nice 19·2코어, 네트워크·PID·마운트 격리, 전체 상한 15분. 비교 기준은 reg01의 V3e base.json(이전 실행).
# 실패해도 고치거나 다시 돌리지 않고 결과를 남긴다. 사용: tools/run_reg04.sh <새 실행 이름>
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); EXP=$(dirname "$HERE"); V5="$EXP/d10_integ_v5_20261130_P4m1"; V3E="$EXP/d5_integ_v3e_20261130_S7c5"
LIST="$V5/baseline/v5_source_29.sha256"; OUT="$HERE/logs/$NAME"; LIMIT=870
for f in "$LIST" "$HERE/logs/reg01/base.json" "$HERE/tools/reg03_regress.py" "$HERE/tools/reg04_compare.py"; do [ -r "$f" ] || { echo "STOP: 필요한 파일 없음 $f" >&2; exit 2; }; done
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2
START=$SECONDS; NODE_DIR=$(dirname "$(command -v node)")
say() { echo "$*" | tee -a "$OUT/summary.txt"; }
left() { echo $((LIMIT - (SECONDS - START))); }
hashes() { (cd "$1" && find candidate tests webtests -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum); }
box() { env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH="$NODE_DIR:/usr/bin:/bin:/usr/local/bin" LANG=C.UTF-8 \
        nice -n 19 taskset -c 0-1 timeout --kill-after=10 "$1" unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && $2" 9>&-; }
say "start $(date +%T) lock held, source list $(sha256sum "$LIST" | cut -c1-12)"
(cd "$V3E" && sha256sum -c --quiet "$HERE/baseline/v3e_copy.sha256" >/dev/null 2>&1) && say "V3e unchanged against baseline/v3e_copy.sha256" || say "V3e CHECK FAILED (base.json 재사용 근거 확인 필요)"
(cd "$V5" && sha256sum -c --quiet "$LIST" > "$OUT/v5_check_start.log" 2>&1) && say "V5 matches source list (start)" || { say "STOP: V5가 소스 목록과 다름"; exit 1; }
mkdir "$OUT/snap"; for s in candidate tests webtests; do cp -r "$V5/$s" "$OUT/snap/$s"; done                 # reg03과 같이 권한 비트를 유지한다
hashes "$OUT/snap" > "$OUT/snap_start.sha256"; say "snap.sha256=$(sha256sum "$OUT/snap_start.sha256" | cut -c1-12)"
mkdir "$OUT/runA"; cp -r "$OUT/snap/." "$OUT/runA/"
box 600 "python3 -s -B '$HERE/tools/reg03_regress.py' '$OUT/runA/candidate/fleet_control' '$OUT/A.json' /tmp/work" > "$OUT/A.log" 2>&1; say "A rc=$? $(date +%T) $(tail -n1 "$OUT/A.log")"
: > "$OUT/webtests.txt"
for f in "$OUT"/runA/webtests/test_*.py "$OUT"/runA/webtests/test_*.cjs; do
  m=${f##*/}; l=$(left); [ "$l" -gt 5 ] || { echo "$m rc=NOT_RUN 전체 상한" >> "$OUT/webtests.txt"; continue; }
  case "$m" in
    *.py)  box $((l<90?l:90)) "cd '$OUT/runA' && D5_TREE='$OUT/runA/candidate' webtests/run.sh candidate/fleet_control ${m%.py}" > "$OUT/web_${m%.py}.log" 2>&1; rc=$?
           echo "$m rc=$rc $(grep -E '^Ran |^OK|^FAILED' "$OUT/web_${m%.py}.log" | tr '\n' ' ')" >> "$OUT/webtests.txt" ;;
    *.cjs) box $((l<90?l:90)) "cd '$OUT/runA' && node webtests/$m candidate/fleet_control/server/fleet_server/static" > "$OUT/web_${m%.cjs}.log" 2>&1; rc=$?
           echo "$m rc=$rc $(tail -n1 "$OUT/web_${m%.cjs}.log")" >> "$OUT/webtests.txt" ;;
  esac
done
say "webtests $(wc -l < "$OUT/webtests.txt") files, nonzero $(grep -vc ' rc=0 ' "$OUT/webtests.txt") $(date +%T)"
hashes "$OUT/snap" > "$OUT/snap_end.sha256"; cmp -s "$OUT/snap_start.sha256" "$OUT/snap_end.sha256" && say "snapshot hash unchanged" || say "SNAPSHOT CHANGED"
(cd "$V5" && sha256sum -c --quiet "$LIST" > "$OUT/v5_check_end.log" 2>&1) && say "V5 matches source list (end)" || say "V5 CHANGED DURING RUN (v5_check_end.log)"
hashes "$OUT/runA" | diff "$OUT/snap_start.sha256" - > "$OUT/runA_files_changed.diff"; say "runA files changed/added by tests: $(grep -c '^[<>]' "$OUT/runA_files_changed.diff")"
if [ -f "$OUT/A.json" ]; then python3 -I -B "$HERE/tools/reg04_compare.py" "$HERE/logs/reg01/base.json" "$OUT/A.json" "$OUT/webtests.txt" > "$OUT/compare.md"; say "compare rc=$? $(grep -m1 '판정' "$OUT/compare.md")"; else say "A.json 없음: 비교하지 못함"; fi
say "end $(date +%T) elapsed=$((SECONDS-START))s (기존 시험 + 단위 webtests. ROS 런타임·Gazebo·RMF·브라우저·실차 아님)"
