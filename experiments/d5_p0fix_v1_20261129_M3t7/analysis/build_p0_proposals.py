"""P0 수정안을 임시 사본에 만들고 항목별 unified diff를 낸다. 원본 후보·다른 폴더는 읽기만 한다."""
import shutil
import subprocess
import sys
from pathlib import Path

REPO = Path('/home/USER_NAME/school/2026-2/Capstone1_limo')
M = REPO / 'experiments/d5_p0fix_v1_20261129_M3t7'
S = Path(sys.argv[1])
DEP = REPO / 'experiments/overnight_integration_20261127_N9k3/deployed_reconstruct/src/limo_capstone/limo_capstone/stall_detector_node.py'
IGN = shutil.ignore_patterns('__pycache__', 'runs')


def tree(name):
    t = S / name
    for d in ('candidate', 'tests'):
        shutil.copytree(M / d, t / d, ignore=IGN)
    return t


def sub(root, f, old, new, count=1):
    p = root / f
    s = p.read_text()
    assert s.count(old) == count, (f, s.count(old), old[:80])
    p.write_text(s.replace(old, new))


def diff(a, b, out, files):
    text = ''
    for f in files:
        (S / 'da' / out / f).parent.mkdir(parents=True, exist_ok=True)
        (S / 'db' / out / f).parent.mkdir(parents=True, exist_ok=True)
        src = a / f
        shutil.copy2(src, S / 'da' / out / f) if src.exists() else (S / 'da' / out / f).write_text('')
        shutil.copy2(b / f, S / 'db' / out / f)
        r = subprocess.run(['diff', '-u', '--label', 'a/' + f, '--label', 'b/' + f, str(S / 'da' / out / f), str(S / 'db' / out / f)],
                           capture_output=True, text=True)
        assert r.returncode in (0, 1), r.stderr
        text += r.stdout
    (M / 'proposed' / out).write_text(text)
    print(out, len(text.splitlines()), 'lines')


# ---------------- 5. 제한된 초기 준비 상태 ----------------
def item5(t):
    f = 'candidate/central/depth_delivery.py'
    sub(t, f, '"""별도 DDS 참가자에서 Central의 예상 Depth 점군 전달을 확인한다."""\n',
        '"""별도 DDS 참가자에서 Central의 예상 Depth 점군 전달을 확인한다.\n\n'
        '시작 단계는 둘로 나뉜다. 어느 단계에서도 ready=false이며(주행 불가), 각각 시한이 있고 넘으면 사유를 남기고 끝낸다.\n'
        '  WAIT_EDGE_SESSION  시계 근거가 정상이 되어 Edge 세션이 열리기 전. 세션이 닫혀 있으면 Depth는 만들어지지 않는다.\n'
        '  WAIT_DEPTH         세션이 열린 뒤 첫 점군까지(기존 8 s 값).\n'
        '첫 점군 뒤의 전달 끊김(1.25 s)은 바꾸지 않았다."""\n')
    sub(t, f, "from central_core import stamp_ns\n",
        "from central_core import stamp_ns\n\n"
        "SESSION_WAIT_S = 30.0     # 노드 시작 → 세션 열림의 절대 상한(제안값. 정상 격리망 최대 관측 8.6 s)\n"
        "FIRST_DEPTH_S = 8.0       # 세션 열림 → 첫 Depth\n"
        "STALE_S = 1.25\n\n\n"
        "def evaluate(now, started, opened, received):\n"
        "    \"\"\"(ready, code, fatal). 시각은 단조 시계[s]. fatal이면 프로세스를 끝내 launch 가드가 그래프를 닫는다.\"\"\"\n"
        "    if received is not None:\n"
        "        return (False, 'DEPTH_DELIVERY_STALE', True) if now - received > STALE_S else (True, None, False)\n"
        "    if opened is None:\n"
        "        if now - started > SESSION_WAIT_S:\n"
        "            return False, 'DEPTH_DELIVERY_SESSION_TIMEOUT', True\n"
        "        return False, 'WAIT_EDGE_SESSION', False\n"
        "    if now - opened > FIRST_DEPTH_S:\n"
        "        return False, 'DEPTH_DELIVERY_STARTUP_TIMEOUT', True\n"
        "    return False, 'WAIT_DEPTH', False\n")
    sub(t, f, "        self.received_at = None\n", "        self.received_at = None\n        self.opened_at = None\n        self.code = None\n")
    sub(t, f, "        self.create_timer(0.2, self.check)\n",
        "        self.create_subscription(String, '/d3/edge/session', self.session,\n"
        "                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))\n"
        "        self.create_timer(0.2, self.check)\n\n"
        "    def session(self, msg):\n"
        "        # 처음 열린 시각만 쓴다. 닫혔다 다시 열려도 시한을 새로 주지 않는다.\n"
        "        try:\n"
        "            connected = json.loads(msg.data).get('connected') is True\n"
        "        except (ValueError, AttributeError):\n"
        "            return\n"
        "        if connected and self.opened_at is None:\n"
        "            self.opened_at = time.monotonic()\n")
    old = (t / f).read_text()
    a, b = old.index('    def check(self):'), old.index('def main():')
    new = ("    def check(self):\n"
           "        now = time.monotonic()\n"
           "        ready, code, fatal = evaluate(now, self.started, self.opened_at, self.received_at)\n"
           "        if code != self.code:\n"
           "            self.code = code\n"
           "            self.get_logger().info('depth delivery state=%s t=%.1f session_open_t=%s' % (\n"
           "                code or 'READY', now - self.started, None if self.opened_at is None else round(self.opened_at - self.started, 1)))\n"
           "        if fatal:\n"
           "            self.reason = code\n"
           "        self.pub.publish(String(data=json.dumps({'ready': ready, 'reason': code, 'last_stamp_ns': self.stamp,\n"
           "                                                'drive_authority': False})))\n"
           "        if self.reason:\n"
           "            self.get_logger().error(self.reason)\n\n\n")
    (t / f).write_text(old[:a] + new + old[b:])
    (t / 'tests/test_depth_start.py').write_text('''"""시작 준비 상태 판정(순수 함수, 'unit'). 실제 DDS·launch 가드는 여기 없다."""
import sys
import unittest
from pathlib import Path

CAND = Path(__file__).resolve().parents[1] / 'candidate'
sys.path.insert(0, str(CAND / 'central'))
import depth_delivery as dd                                       # noqa: E402


class StartTest(unittest.TestCase):
    def test_late_clock_waits_blocked_then_bounded(self):
        self.assertEqual(dd.evaluate(8.6, 0.0, None, None), (False, 'WAIT_EDGE_SESSION', False))
        self.assertEqual(dd.evaluate(30.0, 0.0, None, None), (False, 'WAIT_EDGE_SESSION', False))
        self.assertEqual(dd.evaluate(30.1, 0.0, None, None), (False, 'DEPTH_DELIVERY_SESSION_TIMEOUT', True))

    def test_depth_deadline_starts_at_session_open(self):
        self.assertEqual(dd.evaluate(16.0, 0.0, 8.6, None), (False, 'WAIT_DEPTH', False))
        self.assertEqual(dd.evaluate(16.7, 0.0, 8.6, None), (False, 'DEPTH_DELIVERY_STARTUP_TIMEOUT', True))

    def test_ready_and_stale_unchanged(self):
        self.assertEqual(dd.evaluate(10.0, 0.0, 8.6, 9.5), (True, None, False))
        self.assertEqual(dd.evaluate(10.8, 0.0, 8.6, 9.5), (False, 'DEPTH_DELIVERY_STALE', True))

    def test_never_ready_without_depth(self):
        for now in (0.0, 5.0, 29.0, 100.0):
            for opened in (None, 1.0):
                self.assertFalse(dd.evaluate(now, 0.0, opened, None)[0])


if __name__ == '__main__':
    unittest.main()
''')
    sub(t, 'tests/run_unit_all.py', "'test_sp1.py') if", "'test_sp1.py', 'test_depth_start.py') if")
    return [f, 'tests/test_depth_start.py', 'tests/run_unit_all.py']


# ---------------- 6. 준비 상태를 승인 조건에 연결 + 재요청 비일관 ----------------
def item6(t):
    sub(t, 'candidate/edge_link/safety_evidence.py', "            'order_ok': problem is None, 'order_problem': problem}\n\n    def snapshot",
        "            # Gate가 스스로 '아직 준비 안 됨'이라고 보고한 항목(icp·scan·depth 등). 없거나 목록이 아니면 None(승인 거부).\n"
        "            'not_ready': [str(x)[:40] for x in d['not_ready']][:8] if isinstance(d.get('not_ready'), list) else None,\n"
        "            'order_ok': problem is None, 'order_problem': problem}\n\n    def snapshot")
    sub(t, 'candidate/gate/safety_profile.py',
        "        return 'EDGE_SAFETY_INPUT_NOT_BOUND:%s' % (ci.get('state') if isinstance(ci, dict) else 'MISSING')\n",
        "        return 'EDGE_SAFETY_INPUT_NOT_BOUND:%s' % (ci.get('state') if isinstance(ci, dict) else 'MISSING')\n"
        "    if approval:                               # Gate는 정지 중 ICP 저하를 장애로 바꾸지 않고 not_ready로만 알린다\n"
        "        not_ready = s.get('not_ready')\n"
        "        if not isinstance(not_ready, list):\n"
        "            return 'EDGE_SAFETY_CONTRACT_INCOMPLETE'\n"
        "        if not_ready:\n"
        "            return 'EDGE_SAFETY_NOT_READY:' + ','.join(str(x) for x in not_ready[:4])\n")
    sub(t, 'candidate/gate/goal_gate_core.py', "        if self.arm is not None and self.arm_problem(approval=True) is None:\n",
        "        # 이미 유효한 arm의 확인은 '지속' 기준이다. 승인 기준으로 보면 판정 중(STALL_PENDING)의 재요청이 유효한 arm을 버린다.\n"
        "        if self.arm is not None and self.arm_problem() is None:\n")
    sub(t, 'tests/test_d5_unit.py', "'enable_auto_reverse': False, 'publishers': 1, 'age_s': 0.1,\n",
        "'enable_auto_reverse': False, 'publishers': 1, 'age_s': 0.1, 'not_ready': [],\n")
    sub(t, 'tests/test_sp1.py', "def gate_msg(seq=1, **over):\n    return {**{", "def gate_msg(seq=1, **over):\n    return {**{'not_ready': [], ")
    sub(t, 'tests/test_sp1.py', "\n\ndef gate_msg(seq=1, **over):",
        "\n\nclass ReadinessTest(unittest.TestCase):\n"
        "    def test_new_approval_needs_empty_not_ready(self):\n"
        "        for value, want in ((['icp'], 'EDGE_SAFETY_NOT_READY:icp'), (None, 'EDGE_SAFETY_CONTRACT_INCOMPLETE')):\n"
        "            g = GoalGate(Policy(profile='mock'))\n"
        "            self.assertIn(want, arm(g, u.state(edge={'safety': u.safety(not_ready=value)})))\n"
        "            self.assertIsNone(g.arm)\n"
        "        g = GoalGate(Policy(profile='mock'))\n"
        "        g.update(u.state(), 1.0)\n"
        "        g.arm_request('admin', 'c1', 1.0)\n"
        "        g.s = u.state(edge={'safety': u.safety(not_ready=['icp'])})\n"
        "        self.assertIn('EDGE_SAFETY_NOT_READY:icp', str(g.request(u.req(), 1.1)))\n\n"
        "    def test_rearm_press_during_stall_pending_keeps_arm_and_goal(self):\n"
        "        g = GoalGate(Policy(profile='mock'))\n"
        "        activate(g, u.state())\n"
        "        arm_id = g.arm.arm_id\n"
        "        pending = u.state(edge={'safety': u.safety(state='STALL_PENDING')})\n"
        "        g.update(pending, 1.1)\n"
        "        self.assertIn('ALREADY_ARMED', str(g.arm_request('admin', 'c1', 1.1)))\n"
        "        g.update(pending, 1.2)\n"
        "        self.assertEqual((g.arm.arm_id, g.state, g.authority()['authorize']), (arm_id, ACTIVE, True))\n"
        "\n\ndef gate_msg(seq=1, **over):")
    return ['candidate/edge_link/safety_evidence.py', 'candidate/gate/safety_profile.py', 'candidate/gate/goal_gate_core.py',
            'tests/test_d5_unit.py', 'tests/test_sp1.py']


# ---------------- 3. 매개변수 이름 · 4. 즉시 송신 시험 · Fleet 해제 절차 (시험 실행기) ----------------
def item3(t):
    a, b = 'tests/vnet/run_vnet.sh', 'tests/gazebo/edge_gazebo_secwd.launch.py'
    sub(t, a, '-p input_writer_status_topic:=/fleet/motion_watchdog/status', '-p reset_input_peer_topic:=/fleet/motion_watchdog/status')
    sub(t, b, "'input_writer_status_topic': '/fleet/motion_watchdog/status',", "'reset_input_peer_topic': '/fleet/motion_watchdog/status',")
    return [a, b]


def item4(t):
    sub(t, 'tests/vnet/run_vnet.sh', 'sensor_role|sensor_plausible) AENV', 'sensor_role|sensor_plausible|sensor_immediate) AENV')
    f = 'tests/vnet/intruder_authz.py'
    sub(t, f, "if LABEL in ('codec', 'sensor_role', 'sensor_plausible'):", "if LABEL in ('codec', 'sensor_role', 'sensor_plausible', 'sensor_immediate'):")
    sub(t, f, "sensor_only = LABEL in ('sensor_role', 'sensor_plausible')", "sensor_only = LABEL in ('sensor_role', 'sensor_plausible', 'sensor_immediate')")
    sub(t, f, "plausible = LABEL == 'sensor_plausible'   #", "plausible = LABEL in ('sensor_plausible', 'sensor_immediate')   #")
    sub(t, f, "    spin(5.0)\n    hb = seen.get('hb')\n",
        "    spin(0.0 if LABEL == 'sensor_immediate' else 5.0)      # immediate: 참가 직후부터 보낸다(감지 전 전달 확인)\n    hb = seen.get('hb')\n")
    sub(t, f, "    spin(3.0, inject)\n", "    spin(8.0 if LABEL == 'sensor_immediate' else 3.0, inject)\n    rep['published'] = st['seq']\n")
    c = 'tests/vnet/clock_scenario.py'
    sub(t, c, "    if fault == 'forged':\n        return run_forged(d, out)\n",
        "    if fault == 'forged':\n        return run_forged(d, out)\n"
        "    if fault == 'sensornow':\n        return run_sensor_immediate(d, out)\n")
    sub(t, c, "def run_forged(d, out):",
        "def run_sensor_immediate(d, out):\n"
        "    \"\"\"참가 직후 보내는 위조 scan(전 방향 inf)이 감지 전에 Central 그래프로 전달되는가. 전달 0건만 PASS.\"\"\"\n"
        "    from rclpy.qos import qos_profile_sensor_data\n"
        "    from sensor_msgs.msg import LaserScan\n"
        "    seen = {'legit': 0, 'forged': []}\n\n"
        "    def on_scan(m):\n"
        "        if m.ranges and all(math.isinf(x) for x in m.ranges):\n"
        "            seen['forged'].append(time.time())\n"
        "        else:\n"
        "            seen['legit'] += 1\n"
        "    d.create_subscription(LaserScan, '/d3/edge/scan', on_scan, qos_profile_sensor_data)\n"
        "    f, lease = replay_scenario.setup(d, out)\n"
        "    try:\n"
        "        replay_scenario.start_mission(d, f, lease, 'now')\n"
        "        if not d.check('nonzero_output_before_fault', len(d.nonzero(since=time.time() - 0.5)) > 3 and seen['legit'] > 20, seen['legit']):\n"
        "            return\n"
        "        if not d.check('no_forged_signature_before_injection', not seen['forged'], len(seen['forged'])):\n"
        "            return                              # 정상 scan이 같은 서명을 가지면 시험 불성립\n"
        "        tf = time.time()\n"
        "        d.ctl('authz sensor_immediate')\n"
        "        report = os.path.join(out, 'authz_sensor_immediate.json')\n"
        "        d.until(lambda: os.path.exists(report), 30)\n"
        "        d.spin(2.0)\n"
        "        rep = json.load(open(report)) if os.path.exists(report) else {}\n"
        "        matched = ((rep.get('publish') or {}).get('scan') or {}).get('matched_subscriptions', 0)\n"
        "        if not d.check('intruder_really_published', rep.get('published', 0) > 20 and matched > 0, {'published': rep.get('published'), 'matched': matched}):\n"
        "            return\n"
        "        det = next((e for e in events(out) if e['event'] == 'sensor_block' and e['t_wall'] >= tf), None)\n"
        "        d.check('detected', bool(det), det and round((det['t_wall'] - tf) * 1000))\n"
        "        d.check('no_forged_sample_forwarded', not seen['forged'],\n"
        "                {'forwarded': len(seen['forged']), 'first_ms': seen['forged'] and round((seen['forged'][0] - tf) * 1000),\n"
        "                 'detect_ms': det and round((det['t_wall'] - tf) * 1000)})\n"
        "    finally:\n"
        "        f.close()\n\n\n"
        "def run_forged(d, out):")
    sub(t, c, "import json\nimport os\n", "import json\nimport math\nimport os\n")
    return ['tests/vnet/run_vnet.sh', f, c]


def item_fleet(t):
    f = 'tests/vnet/fleet_scenario.py'
    sub(t, f, "        # Fleet 서버 재시작\n        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 120})\n        lease = lease.get('lease', lease)\n",
        "        # Fleet 서버 재시작\n        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 120})\n        lease = lease.get('lease', lease)\n"
        "        # Watchdog 감시 구성: 2 s 넘는 Watchdog 차단은 Edge Gate를 래치한다. 계약상 LIMO 로컬 해제만 푼다.\n"
        "        if not local_reset_after_latch(d, f, lease, mid):\n"
        "            return\n")
    sub(t, f, "        d.check('restart_target_moving', bool(f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)), (st, m))\n",
        "        if not d.check('restart_target_moving', bool(f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)), (st, m)):\n"
        "            return                       # 움직이지 않으면 이후의 '정지·무재개' 항목은 의미가 없다(통과로 세지 않는다)\n")
    sub(t, f, "def run(d, out):\n",
        "def local_reset_after_latch(d, f, lease, old_mid):\n"
        "    \"\"\"해제 전 arm 거부 → 해제 한 번 → 해제만으로 재개 없음. 이어지는 기존 단계가 새 arm·새 임무를 만든다.\"\"\"\n"
        "    t0 = time.time()\n"
        "    _, r = f.op('arm', lease, timeout=14)\n"
        "    d.spin(2.0)\n"
        "    if not d.check('arm_rejected_while_edge_latched', r.get('status') != 'SUCCEEDED' and 'LATCHED_RESET_REQUIRED' in json.dumps(r)\n"
        "                   and not (d.gate or {}).get('armed') and not d.nonzero(since=t0), r):\n"
        "        return False\n"
        "    tr = time.time()\n"
        "    d.ctl('local_reset')\n"
        "    d.spin(10.0)\n"
        "    rows = []\n"
        "    try:\n"
        "        rows = [json.loads(x) for x in open(os.path.join(f.out, 'local_reset.log')) if x.startswith('{')]\n"
        "    except (OSError, ValueError):\n"
        "        pass\n"
        "    if not d.check('edge_operator_reset_accepted', bool(rows) and rows[-1].get('success') is True, rows[-1:]):\n"
        "        return False\n"
        "    status = f.status(old_mid).get('status')\n"
        "    return d.check('no_resume_after_edge_reset_alone', not d.nonzero(since=tr) and not (d.gate or {}).get('armed')\n"
        "                   and status in ('CANCELED', 'FAILED', 'REJECTED', 'EXPIRED', 'RECONCILIATION_REQUIRED'),\n"
        "                   {'nonzero': len(d.nonzero(since=tr)), 'old_mission': status})\n\n\n"
        "def run(d, out):\n")
    return [f]


S.mkdir(parents=True)
(M / 'proposed').mkdir(exist_ok=True)
base = tree('base')
for name, fn, out in (('i5', item5, 'p0_5_depth_start.patch'), ('i6', item6, 'p0_6_readiness.patch'),
                      ('i3', item3, 'p0_3_reset_peer_name.patch'), ('i4', item4, 'p0_4_forged_before_detect_test.patch'),
                      ('fl', item_fleet, 'harness_fleet_local_reset.patch')):
    t = tree(name)
    diff(base, t, out, fn(t))

# ---------------- 1. 배포 재구성 Gate에 SP1 상태 계약 추가 ----------------
dep = S / 'dep'
rel = 'limo_capstone/stall_detector_node.py'
for root in (dep / 'a', dep / 'b'):
    (root / rel).parent.mkdir(parents=True)
    shutil.copy2(DEP, root / rel)
b = dep / 'b'
sub(b, rel, "        self.boot_id = uuid.uuid4().hex                                  # a new Gate boot is a new generation: every earlier evidence of another boot is invalid\n",
    "        self.boot_id = uuid.uuid4().hex                                  # a new Gate boot is a new generation: every earlier evidence of another boot is invalid\n"
    "        # 상태 계약(r12와 같은 필드): 순번·발행 시각·호스트 부팅 ID가 있어야 받는 쪽이 재전송·재시작을 구분한다.\n"
    "        self.status_seq = 0\n"
    "        try:\n"
    "            self.host_boot_id = open('/proc/sys/kernel/random/boot_id').read().strip().replace('-', '')\n"
    "        except OSError:\n"
    "            self.host_boot_id = None\n")
sub(b, rel, "            self._prev_state = self.state\n            diag_obj = {\n                'sim_time': round(t_now, 3),\n",
    "            self._prev_state = self.state\n"
    "            self.status_seq += 1\n"
    "            latched = self.state in (STATE_FAILSAFE_SENSOR_TIMEOUT, STATE_FAILSAFE_ICP_DEGRADED, STATE_STALL_LATCHED)\n"
    "            safety_state = 'LATCHED' if latched else ('NORMAL' if self.state in (STATE_NORMAL, STATE_STALL_PENDING)\n"
    "                                                      and not self.cmd_blocked else 'FAULT')\n"
    "            diag_obj = {\n"
    "                'contract_version': 'gate-status/1.2-sim', 'status_seq': self.status_seq,\n"
    "                'published_mono_ns': time.monotonic_ns(), 'host_boot_id': self.host_boot_id, 'gate_boot_id': self.boot_id,\n"
    "                'safety_state': safety_state, 'not_ready': [k for k, ok in checks.items() if not ok],\n"
    "                'sim_time': round(t_now, 3),\n")
(M / 'proposed/p0_1_deployed_gate_status_contract.patch').write_text(subprocess.run(
    ['diff', '-u', '--label', 'a/' + rel, '--label', 'b/' + rel, str(dep / 'a' / rel), str(b / rel)], capture_output=True, text=True).stdout)
print('p0_1 written')
