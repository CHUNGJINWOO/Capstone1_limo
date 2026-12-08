#!/usr/bin/env bash
# D3 run_isolated.sh가 만든 lo-only netns(+사설 SHM) 안에서 실행된다. 인자: <ipc> <driver.py> <out> <scenario> <launch 인자...> run_dir:=<D3 run>
# launch를 백그라운드(별도 세션)로 띄우고 드라이버를 앞에서 돌린 뒤, launch 그룹에 SIGINT를 보내 정상 종료를 확인한다.
set -o pipefail
IPC="$1"; DRIVER="$2"; OUT="$3"; SCEN="$4"; shift 4
# [Claude-05] 이 사본은 CAND를 V6 candidate로 고정한다(드라이버가 내 작업 폴더에 있으므로).
HERE="$(cd "$(dirname "$DRIVER")" && pwd)"; CAND="$(cd "$HERE/../../../d11_integ_v6_20261130_K2r7/candidate" && pwd)"
setsid ros2 launch "$CAND/launch/d5_central.launch.py" "ipc:=$IPC" "$@" > "$OUT/central.log" 2>&1 &
L=$!
# 선택: AMCL 진단 기록기(발행 없음). 저장 지도 실행(saved_map.json 존재)에서만 의미가 있다.
DG=""
if [ "${D5_DIAG:-0}" = 1 ] && [ -f "$OUT/saved_map.json" ] && [ -f "$HERE/amcl_diag.py" ]; then
  setsid python3 -s -u "$HERE/amcl_diag.py" "$OUT" "$SCEN" > "$OUT/diag_$SCEN.log" 2>&1 & DG=$!
fi
if [ "$SCEN" = recover ] || [ "$SCEN" = i1_restart ] || [ "${SCEN#i1r_}" != "$SCEN" ]; then
  # 드라이버가 $OUT/restart_central을 만들면 launch 그룹을 내리고, 새 IPC 경로(…/s2)·새 run_dir(…_r2)로 다시 띄운다.
  # central_local은 이미 있는 소켓 경로를 거부하고, launch는 이전 실행 폴더의 파일을 덮어쓰지 않는다.
  python3 -s -u "$DRIVER" "$OUT" "$SCEN" > >(tee "$OUT/driver.log") 2>&1 & DP=$!
  while kill -0 $DP 2>/dev/null; do
    # 첫 재시작: restart_central → central_restarted(_r2). 두 번째(회귀의 반복 재시작): restart_central_2 → central_restarted_2(_r3).
    # IPC 경로는 run_vnet.sh의 net_restart가 쓰는 s2를 다시 쓴다. 앞 central_local이 정상 종료하며 지운다(남아 있으면 지우지 않고 기록 → 시험 실패).
    for N in "" _2; do
      if [ -f "$OUT/restart_central$N" ] && [ ! -f "$OUT/central_restarted$N" ]; then
        SFX=r2; [ "$N" = _2 ] && SFX=r3
        kill -INT -- -$L 2>/dev/null
        for i in $(seq 1 80); do kill -0 $L 2>/dev/null || break; sleep 0.25; done
        kill -0 $L 2>/dev/null && echo "FORCED_KILL central launch (restart$N)" >> "$OUT/restart.log"
        kill -KILL -- -$L 2>/dev/null; wait $L 2>/dev/null
        [ "$N" = _2 ] && [ -e "$(dirname "$IPC")/s2" ] && echo "IPC_PATH_LEFT restart$N" >> "$OUT/restart.log"
        NA=()
        for a in "$@"; do case "$a" in run_dir:=*) mkdir "${a#run_dir:=}_$SFX"; NA+=("${a}_$SFX");; *) NA+=("$a");; esac; done
        setsid ros2 launch "$CAND/launch/d5_central.launch.py" "ipc:=$(dirname "$IPC")/s2" "${NA[@]}" > "$OUT/central_$SFX.log" 2>&1 &
        L=$!
        echo "relaunched$N $(date +%s.%N)" >> "$OUT/restart.log"; touch "$OUT/central_restarted$N"
      fi
    done
    sleep 0.2
  done
  wait $DP; RC=$?
else
  python3 -s -u "$DRIVER" "$OUT" "$SCEN" 2>&1 | tee "$OUT/driver.log"; RC=${PIPESTATUS[0]}
fi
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
