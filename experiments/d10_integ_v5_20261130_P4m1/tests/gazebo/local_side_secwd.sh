#!/usr/bin/env bash
# tests/vnet/local_side.sh와 같고, 드라이버 앞에 Fleet Server + Robot Agent(fleet_bg.py)를 띄운다. 인자: <ipc> <driver.py> <out> <scenario> <launch 인자...>
set -o pipefail
IPC="$1"; DRIVER="$2"; OUT="$3"; SCEN="$4"; shift 4
HERE="$(cd "$(dirname "$DRIVER")" && pwd)"; EXP="$(cd "$HERE/../.." && pwd)"
setsid python3 -s -u "$HERE/fleet_bg.py" "$OUT" >> "$OUT/fleet_bg_$SCEN.log" 2>&1 & FB=$!
set +e; bash "$EXP/tests/vnet/local_side.sh" "$IPC" "$DRIVER" "$OUT" "$SCEN" "$@"; RC=$?
kill -0 $FB 2>/dev/null || echo "FLEET_BG_EXITED_EARLY" | tee -a "$OUT/driver.log"
kill -INT $FB 2>/dev/null; for i in $(seq 1 60); do kill -0 $FB 2>/dev/null || break; sleep 0.25; done; kill -KILL -- -$FB 2>/dev/null
exit $RC
