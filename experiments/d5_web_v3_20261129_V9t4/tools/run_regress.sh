#!/usr/bin/env bash
# 기존 Python 회귀(fleet_control 사본)를 격리해서 돌리고 비교 가능한 JSON을 남긴다. ROS 노드·브라우저 없음. 사용: tools/run_regress.sh <실행 이름>
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd)
RUN="$HERE/logs/$NAME"
mkdir "$RUN" || exit 2
exec 9>>/tmp/d5-testbench-$(id -u).lock
flock -n 9 || { echo "공용 시험 잠금이 사용 중이라 시작하지 않음" | tee "$RUN/summary.txt" >&2; exit 3; }
{ date; uptime; } > "$RUN/load_start.txt"
env -i HOME=/tmp TMPDIR=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 \
  nice -n 19 ionice -c3 taskset -c 0-1 timeout --kill-after=10 560 unshare -rnm bash -c \
  "mount -t tmpfs tmpfs /tmp && cp -a '$HERE/candidate/fleet_control' /tmp/fc && find /tmp/fc -name __pycache__ -type d -prune -exec rm -rf {} + && python3 -s -B '$HERE/webtests/regress.py' /tmp/fc '$RUN/regress.json' /tmp/regress_work" \
  > "$RUN/regress.log" 2>&1 9>&-
echo "regress rc=$? $(date +%H:%M:%S)" | tee "$RUN/summary.txt"
{ date; uptime; } >> "$RUN/load_end.txt"
echo "leftover: $(pgrep -fc -- /tmp/fc)" | tee -a "$RUN/summary.txt"
