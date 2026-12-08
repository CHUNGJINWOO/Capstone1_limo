"""3단계 diff를 만든다. 새 임시 폴더의 후보 사본에 순서대로 변경을 쌓고 단계별 diff만 proposed/에 새 이름으로 쓴다.
후보·다른 폴더는 읽기만 한다. 아무것도 지우거나 옮기지 않으며 시험을 실행하지 않는다."""
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

M = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/d5_p0fix_v1_20261129_M3t7')
SP = Path(sys.argv[1])
S = Path(tempfile.mkdtemp(prefix='step3-', dir=SP))
IGN = shutil.ignore_patterns('__pycache__', 'runs')
WORK = S / 'work'
for part in ('candidate', 'tests'):
    shutil.copytree(M / part, WORK / part, ignore=IGN)
(WORK / 'analysis').mkdir()
for f in ('sp1_regression.sh', 'verify_raw.py', 'vrun.sh'):
    shutil.copy2(M / 'analysis' / f, WORK / 'analysis' / f)


def sub(f, old, new):
    p = WORK / f
    s = p.read_text()
    assert s.count(old) == 1, (f, s.count(old), old[:90])
    p.write_text(s.replace(old, new))


def stage(name, change):
    before = S / ('before_' + name)
    shutil.copytree(WORK, before, ignore=IGN)
    change()
    files = sorted({str(p.relative_to(root)) for root in (before, WORK) for p in root.rglob('*') if p.is_file() and '__pycache__' not in p.parts})
    text = ''
    for f in files:
        a, b = before / f, WORK / f
        if a.exists() and b.exists() and a.read_bytes() == b.read_bytes():
            continue
        assert b.exists(), 'deletion is not allowed: ' + f
        r = subprocess.run(['diff', '-u', '--label', ('a/' + f) if a.exists() else '/dev/null', '--label', 'b/' + f,
                            str(a) if a.exists() else '/dev/null', str(b)], capture_output=True, text=True)
        assert r.returncode == 1, r.stderr
        text += r.stdout
    out = M / 'proposed' / (name + '.patch')
    if out.exists():
        # 이미 낸 diff는 덮어쓰지 않는다. 임시 경로의 시각 줄을 뺀 본문이 같으면 그대로 둔다.
        body = lambda t: [l for l in t.splitlines() if not l.startswith(('--- ', '+++ '))]
        assert body(out.read_text()) == body(text), 'existing patch differs: ' + str(out)
        print(name, 'unchanged')
        return
    out.write_text(text)
    print(name, len(text.splitlines()), 'lines', [l[6:] for l in text.splitlines() if l.startswith('+++ b/')])


def apply_existing(patch):
    subprocess.run(['patch', '-s', '--no-backup-if-mismatch', '-p1', '-d', str(WORK), '-i', str(M / 'proposed' / patch)], check=True)


def a_regression():
    f = 'analysis/sp1_regression.sh'
    sub(f, '# 사용: sp1_regression.sh <접두사>. 장애 시험은', '# 사용: sp1_regression.sh <접두사> <후보 해시 파일>. 장애 시험은')
    sub(f, 'P="$1"\n',
        'P="${1:?접두사}"; BASE="${2:?후보 해시 파일(후보 최상위 기준)}"\n'
        '# 중단 조건(analysis/regress_gate.py): 원자료 보존 실패, 누수, 후보 변경, 예상 밖 FAIL·불성립, 결과 없음, 디스크 부족.\n'
        '# 중단하면 남은 시험을 실행하지 않는다. 다시 돌리지 않으며 이미 만든 기록은 그대로 둔다.\n'
        'abort() { echo "REGRESSION_ABORTED run=$1 reason=$2 code=$3 $(date -Is)"; exit "$3"; }\n')
    sub(f, '  [ -e "runs/$id" ] && { echo "SKIP 이미 있음 $id"; return; }\n', '  [ -e "runs/$id" ] && abort "$id" "run ID already exists" 26\n')
    sub(f, '  for try in 0 1 2 3 4 5 6 7; do\n    local tid="$id"; [ "$try" != 0 ] && tid="$id-t$try"\n',
        '  local tid\n  for try in 0 1 2 3 4 5 6 7; do\n    tid="$id"; [ "$try" != 0 ] && tid="$id-t$try"\n')
    sub(f, '    break\n  done\n}\n',
        '    break\n  done\n'
        '  grep -q \'시작하지 않음\' "runs/$tid.console.log" 2>/dev/null && abort "$tid" "bench lock busy after retries" 27\n'
        '  python3 -I -B analysis/regress_gate.py "runs/$tid" "$BASE" || abort "$tid" "gate" "$?"\n'
        '}\n')
    shutil.copy2(SP / 'regress_gate.py', WORK / 'analysis/regress_gate.py')
    f = 'analysis/verify_raw.py'
    sub(f, "    if 'fleet' in kinds and not (has_db and has_journal):\n",
        "    # func 시험은 Fleet에 명령을 보내지 않아 Agent 저널이 만들어지지 않는 것이 정상이다(그 시험만 저널을 요구하지 않는다).\n"
        "    need_journal = not run.name.endswith('func-shm')\n"
        "    if 'fleet' in kinds and not (has_db and (has_journal or not need_journal)):\n")


def b_readiness():
    apply_existing('p0_6_readiness.patch')
    f = 'candidate/gate/goal_gate_core.py'
    sub(f, "        if op in ('start', 'resume'):\n            problem = self.arm_problem(approval=True)\n            if problem:\n"
           "                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'DRIVE_NOT_AUTHORIZED:' + problem})]\n",
        "        if op in ('start', 'resume'):\n            problem = self.arm_problem(approval=True)\n            if problem:\n"
        "                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'DRIVE_NOT_AUTHORIZED:' + problem})]\n"
        "            problem = mapping_readiness_problem(self.s, self.p)\n            if problem:\n"
        "                return [('event', {'type': 'mapping_rejected', 'op': op, 'code': 'MAPPING_NOT_READY:' + problem})]\n")
    sub(f, "\n\ndef validate(",
        "\n\ndef mapping_readiness_problem(s: Dict[str, Any], p: Policy) -> Optional[str]:\n"
        "    \"\"\"맵핑 임무의 시작 조건: 실시간 SLAM 지도와 유효한 map TF. 목표 판정(validate)과 같은 위치추정 기준을 쓴다.\"\"\"\n"
        "    m: Optional[MapInfo] = s.get('map')\n"
        "    if m is None:\n        return 'MAP_UNAVAILABLE'\n"
        "    if not m.live:\n        return 'MAPPING_NEEDS_LIVE_MAP'\n"
        "    loc = s.get('localization') or {}\n"
        "    if not loc.get('ok') or loc.get('age_s', 1e9) > p.localization_age_max:\n"
        "        return 'LOCALIZATION_INVALID:' + str(loc.get('reason', 'NONE'))\n"
        "    return None\n\n\ndef validate(")
    sub('tests/test_sp1.py', "\n\ndef gate_msg(seq=1, **over):",
        "\n\nclass MappingReadinessTest(unittest.TestCase):\n"
        "    def start(self, **state):\n"
        "        g = GoalGate(Policy(profile='mock'))\n"
        "        g.update(u.state(), 1.0)\n"
        "        g.arm_request('admin', 'c1', 1.0)\n"
        "        assert g.arm is not None, g.last_reject\n"
        "        g.s = u.state(**state)\n"
        "        return g, str(g.mapping_op('start', 1.1))\n\n"
        "    def test_mapping_start_needs_live_map_and_valid_tf(self):\n"
        "        base = u.state()['map']\n"
        "        saved = type(base)('saved-1', 'v1', base.grid, False, 'h')\n"
        "        for over, want in ((dict(localization={'ok': False, 'reason': 'TF_STALE'}), 'LOCALIZATION_INVALID:TF_STALE'),\n"
        "                           (dict(localization={'age_s': 5.0}), 'LOCALIZATION_INVALID'), (dict(map=None), 'MAP_UNAVAILABLE'),\n"
        "                           (dict(map=saved), 'MAPPING_NEEDS_LIVE_MAP')):\n"
        "            g, out = self.start(**over)\n"
        "            self.assertIn('MAPPING_NOT_READY:' + want, out, over)\n"
        "            self.assertEqual(g.mapping, 'IDLE')\n"
        "        g, out = self.start()\n"
        "        self.assertEqual(g.mapping, 'RUNNING', out)\n"
        "\n\ndef gate_msg(seq=1, **over):")


def b_depth():
    apply_existing('p0_5_depth_start.patch')
    f = 'candidate/central/depth_delivery.py'
    sub(f, '첫 점군 뒤의 전달 끊김(1.25 s)은 바꾸지 않았다."""\n',
        '첫 점군 뒤의 전달 끊김(1.25 s)은 바꾸지 않았다.\n'
        '대기는 "아직 준비되지 않음"에만 준다. 시계 감시가 래치한 장애(운행 중 장애와 같은 판정)가 보이면 시한을 기다리지 않고 끝낸다."""\n')
    sub(f, 'def evaluate(now, started, opened, received):\n', 'def evaluate(now, started, opened, received, latched=None):\n')
    sub(f, "    if opened is None:\n        if now - started > SESSION_WAIT_S:\n",
        "    if latched:\n        return False, 'DEPTH_DELIVERY_CLOCK_LATCHED', True\n"
        "    if opened is None:\n        if now - started > SESSION_WAIT_S:\n")
    sub(f, "        self.opened_at = None\n", "        self.opened_at = None\n        self.latched = None\n")
    sub(f, "        self.create_timer(0.2, self.check)\n\n    def session(self, msg):\n",
        "        self.create_subscription(String, '/d5/edge/state', self.edge, 1)\n"
        "        self.create_timer(0.2, self.check)\n\n"
        "    def edge(self, msg):\n"
        "        try:\n"
        "            gate = json.loads(msg.data).get('clock_gate') or {}\n"
        "        except (ValueError, AttributeError):\n"
        "            return\n"
        "        if gate.get('latched') is True and self.latched is None:\n"
        "            self.latched = str(gate.get('reason'))[:80]\n\n"
        "    def session(self, msg):\n")
    sub(f, "        ready, code, fatal = evaluate(now, self.started, self.opened_at, self.received_at)\n",
        "        ready, code, fatal = evaluate(now, self.started, self.opened_at, self.received_at, self.latched)\n")
    f = 'candidate/edge_link/central_local.py'
    sub(f, "'clock_gate': {'ok': False, 'reason': reason}})))", "'clock_gate': {'ok': False, 'reason': reason, 'latched': True}})))")
    sub(f, "                    d['clock_gate'] = {'ok': ok, 'reason': reason}\n",
        "                    d['clock_gate'] = {'ok': ok, 'reason': reason,    # latched: 재시작 전까지 풀리지 않는 장애(준비 대기와 구분)\n"
        "                                       'latched': bool(self.clock_gate.latched or self.net_clock_latched)}\n")
    sub('tests/test_depth_start.py', "    def test_never_ready_without_depth(self):\n",
        "    def test_latched_fault_does_not_wait(self):\n"
        "        for opened in (None, 3.0):\n"
        "            self.assertEqual(dd.evaluate(4.0, 0.0, opened, None, 'CENTRAL_WALL_STEP_JUMP'),\n"
        "                             (False, 'DEPTH_DELIVERY_CLOCK_LATCHED', True))\n"
        "        # 첫 점군 뒤의 판정은 래치 인자와 무관하게 기존과 같다(운행 중 대응은 시계 게이트·Fence가 한다).\n"
        "        self.assertEqual(dd.evaluate(10.0, 0.0, 8.6, 9.5, 'X'), (True, None, False))\n\n"
        "    def test_never_ready_without_depth(self):\n")


def c_startup():
    f = 'tests/vnet/run_vnet.sh'
    sub(f, '[ "$CLOCK" = 1 ] && start_clock\n',
        '# D5_CLOCK_DEFER=1: Edge 시계 보고기를 띄우지 않고 시작한다(시험이 clock_start로 늦게 띄움 — 초기 준비 상태 시험).\n'
        '[ "$CLOCK" = 1 ] && [ "${D5_CLOCK_DEFER:-0}" != 1 ] && start_clock\n')
    shutil.copy2(SP / 'startup_scenario.py', WORK / 'tests/vnet/startup_scenario.py')
    sub('tests/vnet/driver.py', "        elif SCEN.startswith('sp1_'):\n",
        "        elif SCEN.startswith('start_'):\n"
        "            import startup_scenario                  # 초기 시계 준비 상태(대기 중 차단·시한·래치)\n"
        "            startup_scenario.run(d, OUT, SCEN[len('start_'):])\n"
        "        elif SCEN.startswith('sp1_'):\n")


stage('step3A_regression_gate', a_regression)
stage('step3B1_readiness', b_readiness)
stage('step3B2_depth_start', b_depth)
stage('step3C_startup_tests_v3', c_startup)
print('workdir', S)
