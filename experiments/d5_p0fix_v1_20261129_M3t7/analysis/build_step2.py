"""2단계 시험 구성 diff를 만든다. 새 임시 폴더에 사본을 만들고 diff만 proposed/에 쓴다. 아무것도 지우거나 옮기지 않는다."""
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

M = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/d5_p0fix_v1_20261129_M3t7')
S = Path(tempfile.mkdtemp(prefix='step2-', dir=sys.argv[1]))
FILES = ['tests/vnet/run_vnet.sh', 'tests/vnet/sp1_scenario.py', 'tests/vnet/fleet_scenario.py']


def copy(tag):
    for f in FILES:
        (S / tag / f).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(M / f, S / tag / f)
    return S / tag


def sub(root, f, old, new):
    p = root / f
    s = p.read_text()
    assert s.count(old) == 1, (f, s.count(old), old[:80])
    p.write_text(s.replace(old, new))


def diff(a, b, name, files):
    out = M / 'proposed' / name
    assert not out.exists(), out
    text = ''.join(subprocess.run(['diff', '-u', '--label', 'a/' + f, '--label', 'b/' + f, str(a / f), str(b / f)],
                                  capture_output=True, text=True).stdout for f in files)
    out.write_text(text)
    print(name, len(text.splitlines()), 'lines; syntax tree at', b)


base = copy('a')

# 2a+2b: 미선언 매개변수면 시작 거부, 동일 참가자 검사의 음성 시험
b = copy('peer')
f = 'tests/vnet/run_vnet.sh'
sub(b, f, 'start_safety() { env',
    "# 선언되지 않은 매개변수 이름은 ROS가 조용히 무시하므로 Gate를 띄우기 전에 거부한다(종료 78).\n"
    "check_safety_names() { python3 -I - \"$SAFETY_PY\" \"$@\" <<'PY'\n"
    "import re, sys\n"
    "declared = set(re.findall(r\"declare_parameter\\(\\s*['\\\"]([\\w.]+)['\\\"]\", open(sys.argv[1]).read())) | {'use_sim_time'}\n"
    "names = [a.split(':=')[0] for flag, a in zip(sys.argv[2:], sys.argv[3:]) if flag == '-p']\n"
    "bad = [n for n in names if n not in declared]\n"
    "print('safety params checked=%d undeclared=%s' % (len(names), bad))\n"
    "sys.exit(78 if bad or not names or not declared else 0)\n"
    "PY\n"
    "}\n"
    "start_safety() { local P=(-p enabled:=true -p enable_auto_reverse:=false -p enable_auto_rotate_recovery:=false\n"
    "    -p require_operator_unlatch:=$([ \"${D5_SP1_SAFETY_NO_UNLATCH:-0}\" = 1 ] && echo false || echo true) -p depth_mode:=disabled\n"
    "    -p estimator_odom_topic:=/odom_nav2 -p input_exclusive_publishers:=\"['fleet_motion_watchdog']\"\n"
    "    -p reset_input_peer_topic:=\"${D5_SAFETY_RESET_PEER:-/fleet/motion_watchdog/status}\"\n"
    "    -p input_max_abs_linear_x:=0.2 -p input_max_abs_angular_z:=0.6)\n"
    "  [ -n \"${D5_SAFETY_EXTRA_PARAM:-}\" ] && P+=(-p \"$D5_SAFETY_EXTRA_PARAM\")      # 음성 시험: 틀린 이름 넣기\n"
    "  check_safety_names \"${P[@]}\" >> \"$OUT/safety_params.log\" 2>&1 || { echo \"SAFETY_PARAM_CHECK_FAILED $(tail -1 \"$OUT/safety_params.log\")\" >&2; exit 78; }\n"
    "  env")
s = (b / f).read_text()
old_start = s.index('  env "${LINK_ENV[@]}" $(secenv safety_gate)')
old_end = s.index('echo $! > "$OUT/safety.pid"; PIDS+=($!); }', old_start)
s = (s[:old_start] + '  env "${LINK_ENV[@]}" $(secenv safety_gate) "${SECX[@]}" python3 -s -u "$SAFETY_PY" --ros-args -r __node:=stall_detector_node -r /cmd_vel:=/cmd_vel_locked \\\n'
     '    "${P[@]}" >> "$OUT/safety.log" 2>&1 & ' + s[old_end:])
(b / f).write_text(s)
f = 'tests/vnet/sp1_scenario.py'
sub(b, f, "    reply = reset_reply(out)\n",
    "    reply = reset_reply(out)\n"
    "    refuse = os.environ.get('D5_SP1_RESET_EXPECT')\n"
    "    if refuse:      # 동일 참가자 검사 음성 시험: 해제가 그 사유로 거부되고, 그 뒤에도 승인·이동이 없어야 한다\n"
    "        d.check('safety_reset_refused_for_expected_reason', bool(reply) and reply.get('success') is False\n"
    "                and refuse in str(reply.get('message')), reply)\n"
    "        _, r = f.op('arm', lease, timeout=14)\n"
    "        d.spin(5.0)\n"
    "        d.check('no_approval_or_motion_after_refused_reset', r.get('status') != 'SUCCEEDED' and not (d.gate or {}).get('armed')\n"
    "                and not d.nonzero(since=tr), {'arm': str(r)[:200], 'nonzero': len(d.nonzero(since=tr))})\n"
    "        return False\n")
diff(base, b, 'step2a_peer_negative_and_name_guard.patch', ['tests/vnet/run_vnet.sh', 'tests/vnet/sp1_scenario.py'])

# 2c: 서버 재시작 뒤 해제 → 새 승인 → 새 임무로 이동
c = copy('fleet')
f = 'tests/vnet/fleet_scenario.py'
sub(c, f, "    tr = time.time()\n    d.ctl('local_reset')\n    d.spin(10.0)\n    rows = []\n    try:\n"
          "        rows = [json.loads(x) for x in open(os.path.join(f.out, 'local_reset.log')) if x.startswith('{')]\n"
          "    except (OSError, ValueError):\n        pass\n"
          "    if not d.check('edge_operator_reset_accepted', bool(rows) and rows[-1].get('success') is True, rows[-1:]):\n",
    "    def replies():\n"
    "        try:\n"
    "            return [json.loads(x) for x in open(os.path.join(f.out, 'local_reset.log')) if x.startswith('{')]\n"
    "        except (OSError, ValueError):\n"
    "            return []\n"
    "    seen = len(replies())\n"
    "    tr = time.time()\n    d.ctl('local_reset')\n    d.spin(10.0)\n"
    "    rows = replies()[seen:]                      # 이번 요청의 응답만(앞 해제의 성공을 다시 세지 않는다)\n"
    "    if not d.check('edge_operator_reset_accepted', bool(rows) and rows[-1].get('success') is True, rows[-1:]):\n")
sub(c, f, "        st, r = f.op('disarm')\n        d.check('web_disarm',",
    "        # 재시작 뒤 복구: 래치 해제만으로는 움직이지 않고, 새 Lease·arm·임무로만 이동한다.\n"
    "        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 120})\n"
    "        lease = lease.get('lease', lease)\n"
    "        if not local_reset_after_latch(d, f, lease, mid):\n"
    "            return\n"
    "        if not d.wait_armed(f, lease):\n"
    "            return\n"
    "        d.spin(2.0)\n"
    "        d.check('no_motion_before_new_mission_after_restart', not d.nonzero(since=time.time() - 2.0), '')\n"
    "        tx, ty = d.other_end()\n"
    "        t0 = time.time()\n"
    "        st, m = f.mission(tx, ty, lease, 'recovery-1')\n"
    "        if not d.check('new_mission_after_restart_moves', bool(f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)), (st, m)):\n"
    "            return\n"
    "        f.api('POST', f\"/missions/{m.get('mission_id')}/cancel\", 'admin', {})\n"
    "        f.terminal(m.get('mission_id'), 20)\n"
    "        st, r = f.op('disarm')\n        d.check('web_disarm',")
diff(base, c, 'step2c_fleet_recovery_after_restart.patch', ['tests/vnet/fleet_scenario.py'])
print('workdir', S)
