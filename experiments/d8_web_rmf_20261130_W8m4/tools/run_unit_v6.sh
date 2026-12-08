#!/usr/bin/env bash
# [v6path 단위] 작업 사본의 webtests(py·node)와 게이트·관련 Fleet 시험을 격리해서 돌린다. 사용: tools/run_unit_v6.sh <실행 이름> [fleet 시험 모듈...]
set -u
NAME=${1:?실행 이름}; shift
HERE=$(cd "$(dirname "$0")/.." && pwd); W="${TREE:-$HERE/v6path/work}"; OUT="$HERE/logs/$NAME"
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -n 9 || { echo "공용 시험 잠금 사용 중: 실행하지 않음" >&2; exit 75; }
mkdir "$OUT" || exit 2; mkdir "$OUT/run"; for s in candidate tests webtests; do cp -r "$W/$s" "$OUT/run/$s"; done
NODE_DIR=$(dirname "$(command -v node)"); START=$SECONDS; BAD=0
say() { echo "$*" | tee -a "$OUT/summary.txt"; }
box() { env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH="$NODE_DIR:/usr/bin:/bin" LANG=C.UTF-8 nice -n 19 taskset -c 0-1 timeout --kill-after=5 "$1" \
  unshare -rnmpf --mount-proc bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && $2" 9>&-; }
(cd "$OUT/run" && find candidate/fleet_control/server webtests -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum) > "$OUT/inputs.sha256"
say "start $(date +%T) inputs $(sha256sum "$OUT/inputs.sha256" | cut -c1-12)"
for f in "$OUT"/run/webtests/test_*.py "$OUT"/run/webtests/test_*.cjs; do m=${f##*/}
  case "$m" in
    *.py)  box 60 "cd '$OUT/run' && D5_TREE='$OUT/run/candidate' webtests/run.sh candidate/fleet_control ${m%.py}" > "$OUT/${m%.py}.log" 2>&1; rc=$?; tail=$(grep -E '^Ran |^OK|^FAILED' "$OUT/${m%.py}.log" | tr '\n' ' ');;
    *.cjs) box 60 "cd '$OUT/run' && node webtests/$m candidate/fleet_control/server/fleet_server/static" > "$OUT/${m%.cjs}.js.log" 2>&1; rc=$?; tail=$(tail -n1 "$OUT/${m%.cjs}.js.log");;
  esac
  [ $rc = 0 ] || BAD=$((BAD+1)); say "$m rc=$rc $tail"
done
for m in "$@"; do box 120 "cd '$OUT/run/candidate/fleet_control/tests' && PYTHONPATH=../server:../agent/limo_robot_agent:../rmf_adapter:. python3 -s -B -m unittest $m" > "$OUT/$m.log" 2>&1; rc=$?
  [ $rc = 0 ] || BAD=$((BAD+1)); say "$m rc=$rc $(grep -E '^Ran |^OK|^FAILED' "$OUT/$m.log" | tr '\n' ' ')"; done
say "end elapsed=$((SECONDS-START))s bad=$BAD (단위시험. ROS·Gazebo·브라우저·실차 아님)"; exit $((BAD>0))
