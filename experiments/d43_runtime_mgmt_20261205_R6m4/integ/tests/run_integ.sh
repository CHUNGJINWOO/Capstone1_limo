#!/usr/bin/env bash
# [노트북 격리] 통합 후보 실행 관리 시험. 프로젝트는 읽기 전용, 결과 폴더만 쓰기. 사용: run_integ.sh <새 실행 이름>
# 학습 메모: unshare --fork 는 SIGINT·SIGTERM 무시 상태를 자식에게 물린다. timeout 으로 감싸 기본값으로 되돌린다.
set -u
I="$(cd "$(dirname "$0")/.." && pwd)"; ROOT="$(cd "$I/../../.." && pwd)"; OUT="$I/runs/${1:?새 실행 이름}"; mkdir "$OUT" || exit 2
exec 9>>"/tmp/d5-testbench-$(id -u).lock"; flock -w 600 9 || { echo LOCK_BUSY > "$OUT/rc.txt"; exit 75; }
(cd "$I" && sha256sum robot/limo_robot_agent/supervisor.py app/fleet_control/server/fleet_server/readiness.py app/fleet_control/server/fleet_server/static/system_panel.js) > "$OUT/code.sha256"
timeout 900 unshare -rnmpf --mount-proc bash -c "
  mount --bind $ROOT $ROOT && mount -o remount,bind,ro $ROOT && mount --bind $OUT $OUT && mount -o remount,bind,rw $OUT || { echo MOUNT_FAIL; exit 3; }
  mount -t tmpfs tmpfs /tmp && ip link set lo up
  export HOME=/tmp PYTHONDONTWRITEBYTECODE=1
  cd /tmp
  D43_APP=$I/app/fleet_control D43_CAND=$I/robot timeout 850 /usr/bin/python3 -B $I/tests/test_integ_runtime.py -v > $OUT/test.log 2>&1; echo rc=\$? > $OUT/rc.txt
  d=\$(ls -d /tmp/d43_?*/ 2>/dev/null | grep -v -e latch -e life | head -1); [ -n \"\$d\" ] && for f in server.log sup.out suplog/supervisor_events.jsonl; do [ -f \$d\$f ] && cp \$d\$f $OUT/\$(basename \$f); done
  true
"
cat "$OUT/rc.txt"; grep -E " ok$|FAIL|ERROR|^Ran|^OK|Error:" "$OUT/test.log"
