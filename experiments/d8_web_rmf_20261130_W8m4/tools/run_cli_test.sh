#!/usr/bin/env bash
# [Claude-04] 운영 CLI 시험을 격리 network namespace에서 돌린다(ROS·호스트 포트 미사용). 사용: [CAND=<candidate 폴더>] tools/run_cli_test.sh <실행 이름>
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd); W="$HERE/clipath/work"; OUT="$HERE/logs/$NAME"
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2; mkdir "$OUT/run" "$OUT/run/integ"; cp -r "${CAND:-$W/candidate}" "$OUT/run/candidate"; cp -r "$W/integ/field" "$W/integ/tests_cli" "$OUT/run/integ/"
(cd "$OUT/run" && find integ candidate/fleet_control/server candidate/fleet_control/rmf_adapter -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/inputs.sha256"
START=$SECONDS
env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin LANG=C.UTF-8 nice -n 19 timeout --kill-after=5 600 \
  unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && cd '$OUT/run/integ/tests_cli' && python3 -s -B -m unittest -v test_fleet_cli" > "$OUT/test.log" 2>&1 9>&-
rc=$?
echo "rc=$rc elapsed=$((SECONDS-START))s $(grep -E '^Ran |^OK|^FAILED' "$OUT/test.log" | tr '\n' ' ') inputs=$(sha256sum "$OUT/inputs.sha256" | cut -c1-12)" | tee "$OUT/summary.txt"
exit $rc
