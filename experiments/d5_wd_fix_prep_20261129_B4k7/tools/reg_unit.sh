#!/usr/bin/env bash
# 회귀 사본의 단위 시험(ROS 노드·DDS 없음). 공용 flock + 격리 mount·network namespace(tmpfs /tmp, loopback만)에서 돈다.
# 임시 파일은 namespace의 tmpfs에만 생기고 지워진다. 사용: analysis/reg_unit.sh <실행 이름>   (보존 시험은 도구 변경이 얹힌 사본에만 있다)
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd)
RUN="$HERE/logs/$NAME"
mkdir "$RUN" || { echo "이미 있는 실행 이름: $NAME" >&2; exit 2; }
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금이 사용 중이라 시작하지 않음" | tee "$RUN/summary.txt" >&2; exit 3; }
DIST="$(cd "$HERE/../.." && pwd)/../Capstone1_limo_distributed_20261126/capstone_ws/install/dist"
rc=0
run() {   # run <로그 이름> <제한[s]> <명령>
  env -i HOME=/tmp TMPDIR=/tmp PYTHONDONTWRITEBYTECODE=1 PATH=/usr/bin:/bin LANG=C.UTF-8 \
    nice -n 10 timeout --kill-after=10 "$2" unshare -rnm bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && cd '$HERE' && $3" > "$RUN/$1.log" 2>&1 9>&-
  local r=$?; [ "$r" = 0 ] || rc=1
  echo "$1 rc=$r $(date +%H:%M:%S)" | tee -a "$RUN/summary.txt"
}
run test_wd_binding 120 "set +u; source /opt/ros/humble/setup.bash; source '$DIST/setup.bash'; export PYTHONDONTWRITEBYTECODE=1; python3 -s -B tests/test_wd_binding.py"
if [ -f "$HERE/tests/test_preserve_rules.py" ]; then run test_preserve_rules 60 "python3 -s -B tests/test_preserve_rules.py"; fi
echo "leftover: $(pgrep -fc -- "$RUN")" >> "$RUN/summary.txt"
exit $rc
