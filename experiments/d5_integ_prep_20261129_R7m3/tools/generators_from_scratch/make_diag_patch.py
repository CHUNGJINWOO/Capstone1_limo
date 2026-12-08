"""I-1 사본의 시험 장치 3개를 스크래치에 복사해 고치고 unified diff를 만든다(원본은 읽기만). 인자: <I-1 사본> <스크래치 폴더> <패치 출력>"""
import difflib
import sys
from pathlib import Path

base, work, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])


def edit(rel, old, new):
    text = (base / rel).read_text()
    assert text.count(old) == 1, (rel, old, text.count(old))
    return rel, text, text.replace(old, new)


edits = [
    edit('tests/vnet/driver.py',
         "        elif SCEN.startswith('i1_'):\n",
         "        elif SCEN.startswith('i1d_'):\n"
         "            import i1d_scenario                      # I-1 진단: Central 재시작 3조건 관측(제품 코드 변경 없음)\n"
         "            i1d_scenario.run(d, OUT, SCEN[4:])\n"
         "        elif SCEN.startswith('i1_'):\n"),
    edit('tests/vnet/local_side.sh',
         'if [ "$SCEN" = recover ] || [ "$SCEN" = i1_restart ]; then\n',
         'if [ "$SCEN" = recover ] || [ "$SCEN" = i1_restart ] || [ "${SCEN#i1d_}" != "$SCEN" ]; then\n'),
    edit('tests/vnet/wd_observer.py',
         "                          js('wd', ('state', 'reason', 'last_fault', 'heartbeat_age_s', 'agent_boot_id', 'nav_active', 'forwarded')), 10)\n",
         "                          js('wd', ('state', 'reason', 'last_fault', 'heartbeat_age_s', 'agent_boot_id', 'nav_active', 'forwarded',\n"
         "                                    # 진단 계측: Watchdog가 이미 발행하는 유휴 증명 입력(구독 권한·발행 내용 변화 없음)\n"
         "                                    'boot_id', 'ready_to_submit', 'trips', 'rearms', 'nav_status_publishers', 'nav_status_gid',\n"
         "                                    'nav_status_received', 'status_resubscriptions', 'agent_goal_uuids', 'foreign_goal_uuids',\n"
         "                                    'idle_proof_age_s', 'last_cancel_return_code', 'cancel_requests', 'cancel_empty',\n"
         "                                    'cancel_nonempty', 'cancel_rc_nonzero', 'cancel_timeouts', 'gate_status_age_s',\n"
         "                                    'control_loop_age_s')), 10)\n"),
]
chunks = []
for rel, old, new in edits:
    target = work / rel
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(new)
    chunks += difflib.unified_diff(old.splitlines(True), new.splitlines(True), 'a/' + rel, 'b/' + rel)
with open(out, 'x') as f:
    f.write(''.join(chunks))
print('patch lines', len(chunks))
