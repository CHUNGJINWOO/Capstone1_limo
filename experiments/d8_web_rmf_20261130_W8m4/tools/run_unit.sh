#!/usr/bin/env bash
# 단위·Mock 시험(HTTP+SQLite+게이트 판정 코드, node 화면 논리). ROS 노드·DDS·브라우저·Gazebo를 실행하지 않는다.
# 사용(저장소 어디서든): tools/run_unit.sh <실행 이름> [트리 폴더(기본: 후보 폴더 자체)]
#   트리 폴더에는 candidate/ tests/ webtests/ 가 있어야 한다. 3단계 diff를 얹은 임시 트리도 같은 방식으로 돌린다.
# 임시 파일은 격리 mount namespace의 tmpfs /tmp에만 쓴다(호스트에 남지 않는다. Unix 소켓 경로 길이 제한도 피한다).
# 따라서 트리 폴더는 /tmp 밖에 있어야 한다.
# 보호: 공용 flock(비어 있지 않으면 시작하지 않음), nice 19·2코어, 빈 network namespace(loopback만), 새 로그 폴더(덮어쓰지 않음).
set -u
NAME=${1:?실행 이름}
HERE=$(cd "$(dirname "$0")/.." && pwd)
TREE=$(cd "${2:-$HERE}" && pwd)
RUN="$HERE/logs/$NAME"
mkdir "$RUN" || { echo "이미 있는 실행 이름: $NAME" >&2; exit 2; }
LOCK=/tmp/d5-testbench-$(id -u).lock
exec 9>>"$LOCK"
if [ "${D8_LIGHT:-}" = 1 ]; then
  echo "light: ROS 없는 가벼운 단위시험, 공용 잠금 없이 실행(SLOT_QUEUE 규칙 4)" >> "$RUN/summary.txt"
else
  flock -n 9 || { echo "공용 시험 잠금이 사용 중이라 시작하지 않음" | tee "$RUN/summary.txt" >&2; exit 3; }
fi
( cd "$TREE" && find candidate tests webtests -type f ! -path '*/__pycache__/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum ) > "$RUN/inputs.sha256"
{ date; uptime; } > "$RUN/load_start.txt"
run() {   # run <로그 이름> <제한 시간[s]> <셸 명령>
  env -i HOME=/tmp TMPDIR=/tmp D5_TREE="$TREE/candidate" PYTHONDONTWRITEBYTECODE=1 PATH="$(dirname "$(command -v node)"):/usr/bin:/bin" LANG=C.UTF-8 \
    nice -n 19 ionice -c3 taskset -c 0-1 timeout --kill-after=10 "$2" unshare -rnm bash -c "mount -t tmpfs tmpfs /tmp && ip link set lo up && cd '$TREE' && $3" > "$RUN/$1.log" 2>&1 9>&-
  local rc=$?
  echo "$1 rc=$rc $(date +%H:%M:%S)" | tee -a "$RUN/summary.txt"
}
for m in test_d5_web_contract test_d5_followup test_d5_v2_cancel test_d5_v2_guide test_d5_v2_map test_d5_proposal_merged test_d5_v2_mapping_chain probe_recancel; do
  run "$m" 200 "webtests/run.sh candidate/fleet_control $m"
done
for m in $(cd "$TREE/webtests" && ls test_d5_v3_*.py test_d8_*.py 2>/dev/null | sed 's/\.py$//'); do run "$m" 200 "webtests/run.sh candidate/fleet_control $m"; done
for t in test_d5_unit test_sp1; do run "$t" 120 "python3 -s -B tests/$t.py"; done
if [ -f "$TREE/tests/test_depth_start.py" ]; then   # 3단계 diff가 얹힌 트리에만 있다
  run test_depth_start 120 "set +u; source /opt/ros/humble/setup.bash; export PYTHONDONTWRITEBYTECODE=1; python3 -s -B tests/test_depth_start.py"
fi
# 이 시험은 rclpy 모듈 import만 필요하다(노드·DDS는 만들지 않는다). ROS 환경 변수만 불러온다.
run test_adapter_reconcile 120 "set +u; source /opt/ros/humble/setup.bash; export PYTHONDONTWRITEBYTECODE=1; python3 -s -B tests/test_adapter_reconcile.py"
for t in $(cd "$TREE/webtests" && ls *.cjs | grep -v '^e2e'); do run "${t%.cjs}" 60 "node webtests/$t candidate/fleet_control/server/fleet_server/static"; done
{ date; uptime; } > "$RUN/load_end.txt"
echo "leftover: $(pgrep -fc -- "$RUN" )" >> "$RUN/summary.txt"
