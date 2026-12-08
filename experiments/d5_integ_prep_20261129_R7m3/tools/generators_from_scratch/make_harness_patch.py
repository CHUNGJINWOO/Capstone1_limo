"""회귀 시험 장치 diff를 만든다(원본은 읽기만). 인자: <I-1 사본> <스크래치 출력> <패치 출력>"""
import difflib
import sys
from pathlib import Path

base, work, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])


def apply(rel, pairs):
    old = (base / rel).read_text()
    new = old
    for a, b in pairs:
        assert new.count(a) == 1, (rel, a)
        new = new.replace(a, b)
    (work / rel).parent.mkdir(parents=True, exist_ok=True)
    (work / rel).write_text(new)
    return list(difflib.unified_diff(old.splitlines(True), new.splitlines(True), 'a/' + rel, 'b/' + rel))


loop_old = '''    if [ -f "$OUT/restart_central" ] && [ ! -f "$OUT/central_restarted" ]; then
      kill -INT -- -$L 2>/dev/null
      for i in $(seq 1 80); do kill -0 $L 2>/dev/null || break; sleep 0.25; done
      kill -0 $L 2>/dev/null && echo "FORCED_KILL central launch (restart)" >> "$OUT/restart.log"
      kill -KILL -- -$L 2>/dev/null; wait $L 2>/dev/null
      NA=()
      for a in "$@"; do case "$a" in run_dir:=*) mkdir "${a#run_dir:=}_r2"; NA+=("${a}_r2");; *) NA+=("$a");; esac; done
      setsid ros2 launch "$CAND/launch/d5_central.launch.py" "ipc:=$(dirname "$IPC")/s2" "${NA[@]}" > "$OUT/central_r2.log" 2>&1 &
      L=$!
      echo "relaunched $(date +%s.%N)" >> "$OUT/restart.log"; touch "$OUT/central_restarted"
    fi
'''
loop_new = '''    # 첫 재시작: restart_central → central_restarted(_r2). 두 번째(회귀의 반복 재시작): restart_central_2 → central_restarted_2(_r3).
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
'''

chunks = apply('tests/vnet/driver.py', [
    ("        elif SCEN.startswith('i1_'):\n",
     "        elif SCEN.startswith('i1r_'):\n"
     "            import i1r_scenario                      # 서버 결속 수정의 재시작 회귀\n"
     "            i1r_scenario.run(d, OUT, SCEN[4:])\n"
     "        elif SCEN.startswith('i1_'):\n"),
])
chunks += apply('tests/vnet/local_side.sh', [
    ('if [ "$SCEN" = recover ] || [ "$SCEN" = i1_restart ]; then\n',
     'if [ "$SCEN" = recover ] || [ "$SCEN" = i1_restart ] || [ "${SCEN#i1r_}" != "$SCEN" ]; then\n'),
    (loop_old, loop_new),
])
chunks += apply('tests/vnet/wd_observer.py', [
    ("                          js('wd', ('state', 'reason', 'last_fault', 'heartbeat_age_s', 'agent_boot_id', 'nav_active', 'forwarded')), 10)\n",
     "                          js('wd', ('state', 'reason', 'last_fault', 'heartbeat_age_s', 'agent_boot_id', 'nav_active', 'forwarded',\n"
     "                                    # 계측: Watchdog가 이미 발행하는 유휴 증명 입력(구독 권한·발행 내용 변화 없음)\n"
     "                                    'boot_id', 'ready_to_submit', 'trips', 'rearms', 'nav_status_publishers', 'nav_status_gid',\n"
     "                                    'nav_status_received', 'status_resubscriptions', 'agent_goal_uuids', 'foreign_goal_uuids',\n"
     "                                    'idle_proof_age_s', 'last_cancel_return_code', 'cancel_requests', 'cancel_empty',\n"
     "                                    'cancel_nonempty', 'cancel_rc_nonzero', 'cancel_timeouts', 'gate_status_age_s',\n"
     "                                    'control_loop_age_s')), 10)\n"),
    ("js('relay', ('accepted', 'stale_token', 'replayed', 'no_agent', 'bad', 'cancel_timeout'))",
     "js('relay', ('accepted', 'stale_token', 'replayed', 'no_agent', 'bad', 'cancel_timeout', 'late_boot', 'reply_unbound'))"),
])
with open(out, 'x') as f:
    f.write(''.join(chunks))
(work / 'tests/vnet/driver_ok').write_text('')
print('ok')
