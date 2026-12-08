#!/usr/bin/env bash
# 시제품의 격리 빌드와 C++ 단위 시험(네트워크 없음, 설치 변경 없음, 산출물은 이 폴더 안). 사용: tools/build.sh <새 빌드 이름>
# 깨끗한 환경(env -i)으로 colcon을 돌린다: colcon은 환경 전체를 로그에 남기므로 토큰·계정 식별자가 들어가지 않게 한다.
set -u
ID="${1:?새 빌드 이름}"; HERE="$(cd "$(dirname "$0")/.." && pwd)"
[ ! -e "$HERE/build/$ID" ] && [ ! -e "$HERE/logs/$ID" ] || { echo "이미 있는 빌드 이름: $ID" >&2; exit 2; }
exec 9>>"/tmp/d5-testbench-$(id -u).lock"
flock -n 9 || { echo "공용 시험 잠금이 사용 중이라 시작하지 않음" >&2; exit 27; }
mkdir -p "$HERE/logs/$ID" || exit 2
C="--log-base logs/$ID/colcon"
P="--base-paths src --build-base build/$ID --install-base install/$ID"
env -i HOME=/tmp TMPDIR=/tmp LANG=C.UTF-8 PATH=/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 MAKEFLAGS=-j2 \
  nice -n 15 timeout --kill-after=20 900 unshare -rnm --pid --fork --mount-proc bash -c "
    set -e; mount -t tmpfs tmpfs /tmp; ip link set lo up; set +u; source /opt/ros/humble/setup.bash; set -u; cd '$HERE'
    colcon $C build $P --parallel-workers 1 --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=ON
    colcon $C test $P --parallel-workers 1
    colcon test-result --test-result-base build/$ID --verbose
  " > "$HERE/logs/$ID/build.log" 2>&1 9>&-
rc=$?
echo "build rc=$rc $(date +%T)" | tee "$HERE/logs/$ID/summary.txt"
exit $rc
