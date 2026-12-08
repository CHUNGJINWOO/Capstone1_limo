#!/usr/bin/env bash
# [appr03b] 현재 V4(integ/16) 복사본에 시험 파일만 바꾸는 5b 패치를 fuzz 0으로 적용하고 그 5파일만 돌린다. 제품 파일은 바꾸지 않는다.
# 파일마다 전체 로그를 남긴다(거부 code 확인용). 공용 잠금, nice 19·2코어, 네트워크·PID·마운트 격리, 상한 2분, 파일을 지우지 않는다.
# 사용: tools/run_appr03b.sh <새 실행 이름>
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); EXP=$(dirname "$HERE"); V4="$EXP/d9_integ_v4_20261130_J3r8"; P="$HERE/submit/r5_approval"; OUT="$HERE/logs/$NAME"
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2
START=$SECONDS
say() { echo "$*" | tee -a "$OUT/summary.txt"; }
hashes() { (cd "$1" && find candidate tests webtests -type f ! -path '*/__pycache__/*' ! -path 'candidate/central/runs/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum); }
say "start $(date +%T)"
mkdir "$OUT/snap"; for s in candidate tests webtests; do cp -r --no-preserve=mode "$V4/$s" "$OUT/snap/$s"; done
chmod u+x "$OUT/snap/webtests/run.sh"
[ -z "$(find "$OUT/snap" ! -perm -u+w -print -quit)" ] || { say "STOP: 쓰기 권한 없는 사본"; exit 1; }
(cd "$OUT/snap" && sha256sum -c --quiet "$P/5b_base_v4.sha256") > "$OUT/base_check.log" 2>&1 || { say "STOP: V4의 대상 5파일이 패치 기준과 다름"; exit 1; }
hashes "$OUT/snap" > "$OUT/v4_before_patch.sha256"
sha256sum "$P/5b_tests_followup.patch" > "$OUT/patches.sha256"
(cd "$OUT/snap" && patch -p1 --fuzz=0 --no-backup-if-mismatch -i "$P/5b_tests_followup.patch") > "$OUT/apply.log" 2>&1 || { say "STOP: patch apply FAILED"; exit 1; }
hashes "$OUT/snap" > "$OUT/snap.sha256"
say "V4 copy $(sha256sum "$OUT/v4_before_patch.sha256" | cut -c1-12) -> patched $(sha256sum "$OUT/snap.sha256" | cut -c1-12); changed files $(diff "$OUT/v4_before_patch.sha256" "$OUT/snap.sha256" | grep -c '^>')"
box() { local left=$((110-(SECONDS-START))); [ $left -gt 5 ] || return 124; [ $left -lt $1 ] || left=$1
  env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH="/usr/bin:/bin:/usr/local/bin" LANG=C.UTF-8 \
    nice -n 19 taskset -c 0-1 timeout --kill-after=5 "$left" unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && $2" 9>&-; }
BAD=0
one() { local rc note=OK; box 60 "$2" > "$OUT/$1.log" 2>&1; rc=$?
  [ $rc = 0 ] || note="FAIL(rc=$rc)"
  grep -qE '^Ran [1-9][0-9]* test' "$OUT/$1.log" || note="FAIL(시험 0개·NOT_RUN rc=$rc)"; grep -qE 'skipped=|expected failures=' "$OUT/$1.log" && note="FAIL(건너뜀)"
  [ "$note" = OK ] || BAD=1; say "$1 $note $(grep -E '^Ran |^FAILED|^OK' "$OUT/$1.log" | tail -n2 | tr '\n' ' ')"; }
one test_d8_s1_mission_types "cd '$OUT/snap' && D5_TREE='$OUT/snap/candidate' webtests/run.sh candidate/fleet_control test_d8_s1_mission_types"
FC="$OUT/snap/candidate/fleet_control"; PP="$FC/server:$FC/agent/limo_robot_agent:$FC/rmf_adapter:$FC/tests"
for m in test_r3_r4_http test_safety_context_v1_http test_server_agent_safety_e2e test_static_dashboard; do
  one "$m" "cd '$FC/tests' && PYTHONPATH='$PP' python3 -s -B -m unittest -v $m"
done
say "end elapsed=$((SECONDS-START))s bad=$BAD (기존 시험·단위만. ROS 런타임·Gazebo·실차 아님)"
exit $BAD
