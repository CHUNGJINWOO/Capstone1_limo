#!/usr/bin/env bash
# [노트북 격리] net/pid/mount namespace 안에서 실행(프로젝트 읽기 전용, 결과 폴더만 쓰기). 사용: run_tests.sh <새 실행 이름>
set -u
E="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$E/../.." && pwd)"; OUT="$E/runs/${1:?새 실행 이름}"; mkdir "$OUT" || exit 2
sed "s|\$1| |" /dev/null > "$OUT/.start"
timeout 600 unshare -rnmpf --mount-proc bash -c "
  mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
  mount -t tmpfs tmpfs /tmp && ip link set lo up
  export HOME=/tmp PYTHONDONTWRITEBYTECODE=1
  cd /tmp
  /usr/bin/python3 -B $E/tests/test_runtime.py > $OUT/test.log 2>&1; echo rc=\$? > $OUT/rc.txt
  d=\$(ls -d /tmp/d43_* | head -1); for f in server.log sup.out gw.log suplog/supervisor_events.jsonl; do [ -f \$d/\$f ] && cp \$d/\$f $OUT/\$(basename \$f); done
"
cat "$OUT/rc.txt"; tail -n 40 "$OUT/test.log"
