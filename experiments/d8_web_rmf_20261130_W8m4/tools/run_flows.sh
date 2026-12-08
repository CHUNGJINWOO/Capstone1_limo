#!/usr/bin/env bash
# [연결 흐름] 현재 V4 복사본에 새 시험 파일 2개(submit/r6_flows)를 더해 그 두 시험만 돌린다. 제품 파일은 바꾸지 않는다.
# 웹 흐름: HTTP 처리기·실제 게이트 코어·모의 Nav2. RMF: MissionRunner + loopback HTTP 서버 + 모의 Agent(Open-RMF core 아님).
# 공용 잠금, nice 19·2코어, 네트워크(loopback만)·PID·마운트 격리, 상한 2분, 파일을 지우지 않는다. 사용: tools/run_flows.sh <새 실행 이름>
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); EXP=$(dirname "$HERE"); V4="$EXP/d9_integ_v4_20261130_J3r8"; P="$HERE/submit/r6_flows/flows.patch"; OUT="$HERE/logs/$NAME"
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2
START=$SECONDS
say() { echo "$*" | tee -a "$OUT/summary.txt"; }
say "start $(date +%T)"
mkdir "$OUT/snap"; for s in candidate tests webtests; do cp -r --no-preserve=mode "$V4/$s" "$OUT/snap/$s"; done
chmod u+x "$OUT/snap/webtests/run.sh"
(cd "$OUT/snap" && patch -p1 --fuzz=0 --no-backup-if-mismatch -i "$P") > "$OUT/apply.log" 2>&1 || { say "STOP: patch apply FAILED"; exit 1; }
(cd "$OUT/snap" && find candidate tests webtests -type f ! -path '*/__pycache__/*' ! -path 'candidate/central/runs/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/snap.sha256"
sha256sum "$P" > "$OUT/patches.sha256"
say "input snap.sha256=$(sha256sum "$OUT/snap.sha256" | cut -c1-12)"
BAD=0
for m in test_d8_connected_flow test_d8_rmf_flow; do
  left=$((110-(SECONDS-START))); [ $left -gt 5 ] || { say "$m NOT_RUN 시간 상한"; BAD=1; continue; }
  env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin:/usr/local/bin LANG=C.UTF-8 \
    nice -n 19 taskset -c 0-1 timeout --kill-after=5 $((left<60?left:60)) unshare -rnmpf --mount-proc \
    bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && cd '$OUT/snap' && D5_TREE='$OUT/snap/candidate' webtests/run.sh candidate/fleet_control -v $m" > "$OUT/$m.log" 2>&1 9>&-
  rc=$?; note=OK
  [ $rc = 0 ] || note="FAIL(rc=$rc)"
  grep -qE '^Ran [1-9][0-9]* test' "$OUT/$m.log" || note="FAIL(시험 0개·NOT_RUN rc=$rc)"; grep -qE 'skipped=' "$OUT/$m.log" && note="FAIL(건너뜀)"
  [ "$note" = OK ] || BAD=1
  say "$m $note $(grep -E '^Ran |^FAILED|^OK' "$OUT/$m.log" | tail -n2 | tr '\n' ' ')"
done
say "end elapsed=$((SECONDS-START))s bad=$BAD (모의 Central·Agent·Nav2의 연결 시험. 실제 ROS·Gazebo·Open-RMF·로봇 아님)"
exit $BAD
