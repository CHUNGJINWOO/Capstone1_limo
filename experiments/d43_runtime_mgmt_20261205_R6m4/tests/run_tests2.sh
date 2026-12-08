#!/usr/bin/env bash
# [노트북 격리] 후보 2 시험. 앱 원본은 읽기 전용으로 묶고, tmpfs 에 사본을 만들어 readiness.py 만 후보로 바꾼다. 사용: run_tests2.sh <새 실행 이름>
set -u
E="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$E/../.." && pwd)"; OUT="$E/runs/${1:?새 실행 이름}"; mkdir "$OUT" || exit 2
APP="$ROOT/experiments/d31_final_integration_20261204_F1n0/app/fleet_control"
timeout 900 unshare -rnmpf --mount-proc bash -c "
  mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
  mount -t tmpfs tmpfs /tmp && ip link set lo up
  export HOME=/tmp PYTHONDONTWRITEBYTECODE=1
  mkdir /tmp/app && cp -r $APP/. /tmp/app/ && cp $E/cand2/server/fleet_server/readiness.py /tmp/app/server/fleet_server/readiness.py
  cd /tmp
  D43_APP=/tmp/app D43_CAND=$E/cand2 /usr/bin/python3 -B $E/tests/test_runtime2.py > $OUT/test.log 2>&1; echo rc=\$? > $OUT/rc.txt
  d=\$(ls -d /tmp/d43_?*/ | grep -v latch | head -1); for f in server.log sup.out suplog/supervisor_events.jsonl suplog/arm_used.jsonl suplog/children.jsonl; do [ -f \$d\$f ] && cp \$d\$f $OUT/\$(basename \$f); done
  true
"
cat "$OUT/rc.txt"; grep -E "ok$|FAIL|ERROR|^Ran|^OK|mission status" "$OUT/test.log"; tail -n 3 "$OUT"/reg_*.log
