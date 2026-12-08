#!/usr/bin/env bash
# 격리 확인 시험. 사용: tools/run_tests.sh <빌드 이름> <새 실행 이름> <plain|secure> [시나리오...]
# 전용 user·net·mount·PID namespace: loopback만, 새 tmpfs /tmp·/dev/shm(키 저장소와 공유 메모리는 호스트에 남지 않음), core 없음.
# 보안 정책 생성기는 통합 사본(M6c4)의 security/make_policy.py를 읽기만 한다. 실제 Nav2·로봇·운영 서버에 닿지 않는다.
set -u
BUILD="${1:?빌드 이름}"; RUN="${2:?새 실행 이름}"; MODE="${3:?plain|secure}"; shift 3
HERE="$(cd "$(dirname "$0")/.." && pwd)"; EXPS="$(cd "$HERE/.." && pwd)"
BIN="$HERE/install/$BUILD/nav_cancel_proof/lib/nav_cancel_proof/nav_proof_node"
[ -x "$BIN" ] || { echo "빌드 산출물 없음: $BIN" >&2; exit 3; }
case "$MODE" in plain|secure) ;; *) echo "plain 또는 secure" >&2; exit 2;; esac
[ ! -e "$HERE/runs/$RUN" ] || { echo "run 폴더가 이미 있음" >&2; exit 2; }
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금이 사용 중이라 시작하지 않음" >&2; exit 27; }
mkdir -p "$HERE/runs" "$HERE/logs/run-$RUN" || exit 2
env -i HOME=/tmp TMPDIR=/tmp LANG=C.UTF-8 PATH=/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 \
  PROTO_POLICY_TOOL="$EXPS/d5_integ_v2_20261129_M6c4/security" \
  nice -n 10 timeout --kill-after=20 600 unshare -rnm --pid --fork --kill-child --mount-proc bash -c '
    set -e; mount -t tmpfs tmpfs /tmp; mount -t tmpfs -o size=256m tmpfs /dev/shm; ip link set lo up
    set +u; source /opt/ros/humble/setup.bash; set -u; export ROS_LOG_DIR=/tmp/roslog
    cd "$1"; shift; exec python3 -s -B tests/run_proof_tests.py "$@"
  ' bash "$HERE" "$BIN" "$HERE/runs/$RUN" "$MODE" "$@" > "$HERE/logs/run-$RUN/console.log" 2>&1 9>&-
rc=$?
echo "run $RUN mode=$MODE rc=$rc $(grep -a '^PROOF_TESTS' "$HERE/logs/run-$RUN/console.log" | tail -1) $(date +%T)" | tee "$HERE/logs/run-$RUN/summary.txt"
exit $rc
