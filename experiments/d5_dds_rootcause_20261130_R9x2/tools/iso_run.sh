#!/usr/bin/env bash
# 시험을 독립 namespace에서 실행한다: user+net(lo만)+ipc+mount(전용 tmpfs /dev/shm)+pid. 호스트 /dev/shm·호스트 망·다른 세션에 흔적을 남기지 않는다.
# 사용: iso_run.sh <명령> [인자...]   (공용 잠금은 호출자가 잡는다: flock -n /tmp/d5-testbench-<uid>.lock tools/iso_run.sh …)
# 안에서 보이는 /dev/shm은 비어 있는 사설 tmpfs이고 namespace가 끝나면 사라진다(호스트 폴백 없음: 마운트 실패 시 시작하지 않는다).
set -euo pipefail
exec env --default-signal=INT,QUIT unshare -r -n -i -m --pid --fork --kill-child --mount-proc bash -eo pipefail -c '
  ip link set lo up || { echo ISO_INIT_FAILED_LO >&2; exit 3; }
  mount --make-rprivate / && mount -t tmpfs -o size=1g,mode=1777,nosuid,nodev d5-r9x2-shm /dev/shm || { echo ISO_INIT_FAILED_SHM >&2; exit 3; }
  exec "$@"' iso "$@"
