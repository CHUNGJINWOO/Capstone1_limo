#!/usr/bin/env bash
# [reg03] 통합본 V4의 복사본만 실행한다(V4·V3e는 읽기만). A: T1 없이 기존 Fleet 시험 전 파일 + 새 webtests. B: 복사본의 복사본에 T1을 적용해 T1 대상 파일만.
# 공용 잠금, nice 19·2코어, 네트워크·PID·마운트 격리, 전체 상한 20분. 기준은 reg01의 V3e base.json을 비교에만 쓴다.
# 사용: tools/run_reg03.sh <새 실행 이름>
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); EXP=$(dirname "$HERE"); V4="$EXP/d9_integ_v4_20261130_J3r8"; V3E="$EXP/d5_integ_v3e_20261130_S7c5"
OUT="$HERE/logs/$NAME"
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2
START=$SECONDS; NODE_DIR=$(dirname "$(command -v node)")
say() { echo "$*" | tee -a "$OUT/summary.txt"; }
hashes() { (cd "$1" && find . -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum); }
box() { env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH="$NODE_DIR:/usr/bin:/bin:/usr/local/bin" LANG=C.UTF-8 \
        nice -n 19 taskset -c 0-1 timeout --kill-after=10 "$1" unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && $2" 9>&-; }
say "start $(date +%T) lock held"
(cd "$V3E" && sha256sum -c --quiet "$HERE/baseline/v3e_copy.sha256" >/dev/null 2>&1) && say "V3e unchanged against baseline/v3e_copy.sha256" || say "V3e CHECK FAILED (base.json 재사용 근거 확인 필요)"
mkdir "$OUT/snap"; for s in candidate tests webtests; do cp -r "$V4/$s" "$OUT/snap/$s"; done
hashes "$OUT/snap" > "$OUT/snap_start.sha256"
# --- A: T1 없이 전체
mkdir "$OUT/runA"; cp -r "$OUT/snap/." "$OUT/runA/"
box 1000 "python3 -s -B '$HERE/tools/reg03_regress.py' '$OUT/runA/candidate/fleet_control' '$OUT/A.json' /tmp/work" > "$OUT/A.log" 2>&1; say "A rc=$? $(date +%T) $(tail -n1 "$OUT/A.log")"
# --- 새 시험(webtests)
: > "$OUT/webtests.txt"
for f in "$OUT"/runA/webtests/test_*.py; do m=$(basename "$f" .py)
  box 90 "cd '$OUT/runA' && D5_TREE='$OUT/runA/candidate' webtests/run.sh candidate/fleet_control $m" > "$OUT/web_$m.log" 2>&1; rc=$?
  echo "$m rc=$rc $(grep -E '^Ran |^OK|^FAILED' "$OUT/web_$m.log" | tr '\n' ' ')" >> "$OUT/webtests.txt"; done
for f in "$OUT"/runA/webtests/test_*.cjs; do m=$(basename "$f" .cjs)
  box 90 "cd '$OUT/runA' && node webtests/$m.cjs candidate/fleet_control/server/fleet_server/static" > "$OUT/web_$m.log" 2>&1; rc=$?
  echo "$m(js) rc=$rc $(tail -n1 "$OUT/web_$m.log")" >> "$OUT/webtests.txt"; done
say "webtests $(wc -l < "$OUT/webtests.txt") files, nonzero rc $(grep -vc ' rc=0 ' "$OUT/webtests.txt") $(date +%T)"
# --- B: T1 적용 사본(대상 파일만)
mkdir "$OUT/runB"; cp -r "$OUT/snap/." "$OUT/runB/"
T1="$HERE/submit/r2/T1_regression_test_accounts/T1.patch"
(cd "$OUT/runB" && patch -p1 --fuzz=0 --no-backup-if-mismatch -i "$T1") > "$OUT/T1_apply.log" 2>&1 || { say "T1 apply FAILED"; exit 1; }
MODS=$(grep '^+++ b/' "$T1" | sed 's#.*/##; s#\.py.*##' | tr '\n' ' ')
(cd "$OUT/runB" && grep '^+++ b/' "$T1" | sed 's#^+++ b/##; s#\t.*##' | xargs sha256sum) > "$OUT/T1_patched.sha256"; sha256sum "$T1" >> "$OUT/T1_patched.sha256"
box 500 "python3 -s -B '$HERE/tools/reg03_regress.py' '$OUT/runB/candidate/fleet_control' '$OUT/B_T1.json' /tmp/work $MODS" > "$OUT/B_T1.log" 2>&1; say "B(T1) rc=$? $(date +%T) $(tail -n1 "$OUT/B_T1.log")"
hashes "$OUT/snap" > "$OUT/snap_end.sha256"; cmp -s "$OUT/snap_start.sha256" "$OUT/snap_end.sha256" && say "snapshot hash unchanged" || say "SNAPSHOT CHANGED"
hashes "$OUT/runA" | diff "$OUT/snap_start.sha256" - > "$OUT/runA_files_changed.diff"; say "runA files changed/added by tests: $(grep -c '^[<>]' "$OUT/runA_files_changed.diff")"
python3 -I -B "$HERE/tools/reg03_compare.py" "$HERE/logs/reg01/base.json" "$OUT/A.json" "$OUT/B_T1.json" > "$OUT/compare.md"; say "compare rc=$?"
say "end $(date +%T) elapsed=$((SECONDS-START))s (기존 시험 + 단위 webtests. ROS 런타임·Gazebo·RMF·브라우저·실차 아님)"
