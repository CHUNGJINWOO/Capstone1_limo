#!/usr/bin/env bash
# restore1 필수 회귀. 사용(저장소 어디서나): run_regression.sh
#   1) 체크포인트 회귀 41건  2) 복구 검증 규칙  3) 실제 격리 시험 기록 재생  4) 노드 생성자 대역
#   5) 실제 ROS 노드 생성(필수) — D5_ALLOW_ROS_RUNTIME=1(별도 승인)일 때만 실행
# 종료 코드: 0 = 1–5 모두 통과, 1 = 실패 있음, 2 = INCOMPLETE(1–4 통과, 5 미실행), 75 = 공용 잠금 사용 중(시작하지 않음)
# 공용 flock(/tmp/d5-testbench-<uid>.lock)을 잡고 돈다. 기존 로그는 덮어쓰지 않는다. 아무것도 지우지 않는다.
# 시험이 만드는 임시 폴더 위치는 CKPT_TMP로 정한다(기본 /tmp, 남겨 둔다).
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; EXP="$(cd "$HERE/../.." && pwd)"
exec 9> "/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "다른 D5 시험이 실행 중(잠금) — 시작하지 않음" >&2; exit 75; }
OUT="$EXP/logs/restore1_regression_$(date +%Y%m%dT%H%M%S)"
[ ! -e "$OUT" ] || { echo "로그 폴더 존재" >&2; exit 3; }; mkdir -p "$OUT"
( cd "$EXP" && find candidate_restore1/central candidate_restore1/launch tests/restore1 -type f ! -path '*/__pycache__/*' -print0 \
  | LC_ALL=C sort -z | xargs -0 sha256sum ) > "$OUT/inputs.sha256"
{ date -Is; uname -r; cat /proc/loadavg; } > "$OUT/env.txt"
FAIL=0
run() {  # 이름 명령...
  local name="$1"; shift
  env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 \
    CKPT_TMP="${CKPT_TMP:-}" TMPDIR="${CKPT_TMP:-/tmp}" \
    timeout --kill-after=10 240 bash -c 'set +u; source /opt/ros/humble/setup.bash; cd "$0"; exec "$@"' "$EXP" "$@" > "$OUT/$name.log" 2>&1 9>&-
  local rc=$?; [ $rc -eq 0 ] || FAIL=1
  echo "$name rc=$rc $(grep -E '^Ran |^OK|^FAILED' "$OUT/$name.log" | tr '\n' ' ')" | tee -a "$OUT/summary.txt"
}
run 1_checkpoint_legacy python3 -s -B tests/restore1/test_map_checkpoint.py
run 2_restore_core python3 -s -B tests/restore1/test_restore_core.py
run 3_restore_replay python3 -s -B tests/restore1/test_restore_replay.py
run 4_node_construct_stub python3 -s -B tests/restore1/test_node_construct_stub.py
if [ "${D5_ALLOW_ROS_RUNTIME:-0}" = 1 ]; then
  bash "$HERE/run_ros_node_construct.sh" "$OUT/5_ros" > "$OUT/5_ros_node_construct.log" 2>&1 9>&-; R5=$?
  [ $R5 -eq 0 ] || FAIL=1; echo "5_ros_node_construct rc=$R5" | tee -a "$OUT/summary.txt"
else
  echo "5_ros_node_construct NOT_RUN (추가 ROS 런타임 별도 승인 필요)" | tee -a "$OUT/summary.txt"
fi
if [ $FAIL -ne 0 ]; then RESULT=FAIL; RC=1
elif [ "${D5_ALLOW_ROS_RUNTIME:-0}" != 1 ]; then RESULT=INCOMPLETE; RC=2
else RESULT=PASS; RC=0; fi
cat /proc/loadavg >> "$OUT/env.txt"
echo "RESULT=$RESULT" | tee -a "$OUT/summary.txt"; echo "$OUT"
exit $RC
