#!/usr/bin/env bash
# D3 run_isolated.sh가 만든 lo-only netns(+사설 SHM) 안에서 실행된다. 인자: <ipc> <driver.py> <out> <scenario> <launch 인자...> run_dir:=<D3 run>
# launch를 백그라운드(별도 세션)로 띄우고 드라이버를 앞에서 돌린 뒤, launch 그룹에 SIGINT를 보내 정상 종료를 확인한다.
set -o pipefail
IPC="$1"; DRIVER="$2"; OUT="$3"; SCEN="$4"; shift 4
HERE="$(cd "$(dirname "$DRIVER")" && pwd)"; CAND="$(cd "$HERE/../../candidate" && pwd)"
setsid ros2 launch "$CAND/launch/d5_central.launch.py" "ipc:=$IPC" "$@" > "$OUT/central.log" 2>&1 &
L=$!
# 선택: AMCL 진단 기록기(발행 없음). 저장 지도 실행(saved_map.json 존재)에서만 의미가 있다.
DG=""
if [ "${D5_DIAG:-0}" = 1 ] && [ -f "$OUT/saved_map.json" ] && [ -f "$HERE/amcl_diag.py" ]; then
  setsid python3 -s -u "$HERE/amcl_diag.py" "$OUT" "$SCEN" > "$OUT/diag_$SCEN.log" 2>&1 & DG=$!
fi
python3 -s -u "$DRIVER" "$OUT" "$SCEN" 2>&1 | tee "$OUT/driver.log"; RC=${PIPESTATUS[0]}
if [ -n "$DG" ]; then
  kill -0 $DG 2>/dev/null || echo "DIAG_EXITED_EARLY" | tee -a "$OUT/driver.log"
  kill -INT -- -$DG 2>/dev/null; for i in $(seq 1 20); do kill -0 $DG 2>/dev/null || break; sleep 0.25; done; kill -KILL -- -$DG 2>/dev/null
fi
{ echo "== local ns interfaces"; ip -o link show; echo "== local ns udp sockets"; ss -uanp; echo "== /dev/shm"; ls /dev/shm | head -40; ls /dev/shm | wc -l; grep d3-local-shm /proc/self/mountinfo; df -B1 /dev/shm; du -sb /dev/shm; } > "$OUT/local_ns.txt" 2>&1
if kill -0 $L 2>/dev/null; then
  kill -INT -- -$L 2>/dev/null
  for i in $(seq 1 80); do kill -0 $L 2>/dev/null || break; sleep 0.25; done
  if kill -0 $L 2>/dev/null; then echo "FORCED_KILL central launch" | tee -a "$OUT/driver.log"; kill -KILL -- -$L 2>/dev/null; fi
else
  echo "central launch already exited" >> "$OUT/driver.log"
fi
exit $RC
