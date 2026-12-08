"""step4 제안 diff 생성(원본은 읽기만). 새 임시 폴더에 a/(원본 사본)·b/(수정본)를 만들고 unified diff를 지정 폴더에 새 파일로 쓴다.
각 치환은 대상 문자열이 정확히 한 번 있을 때만 한다. 이미 있는 출력 파일은 덮어쓰지 않는다. 사용: make_step4.py <후보 최상위> <작업 폴더>"""
import difflib
import sys
from pathlib import Path

ROOT, WORK = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()


def edit(text, old, new, where):
    n = text.count(old)
    if n != 1:
        raise SystemExit('%s: expected 1 match, found %d: %r' % (where, n, old[:70]))
    return text.replace(old, new)


def build(name, changes, new_files=()):
    chunks = []
    for rel, edits in changes.items():
        a = (ROOT / rel).read_text()
        b = a
        for old, new in edits:
            b = edit(b, old, new, rel)
        for side, body in (('a', a), ('b', b)):
            p = WORK / name / side / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(body)
        if rel.endswith('.py'):
            compile(b, rel, 'exec')                                # 문법 확인(실행하지 않음)
        chunks += difflib.unified_diff(a.splitlines(True), b.splitlines(True), 'a/' + rel, 'b/' + rel)
    for rel, body in new_files:
        if (ROOT / rel).exists():
            raise SystemExit('new file already exists: ' + rel)
        p = WORK / name / 'b' / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(body)
        chunks += difflib.unified_diff([], body.splitlines(True), '/dev/null', 'b/' + rel)
    out = ROOT / 'proposed' / (name + '.patch')
    with open(out, 'x') as f:
        f.write(''.join(chunks))
    print('wrote', out.relative_to(ROOT), len(''.join(chunks).splitlines()), 'lines')


# ───────────────────────── 4A: 구간 분리 계측(환경 변수로만 켜짐) ─────────────────────────
REP = 'candidate/edge_link/edge_clock_reporter.py'
NET = 'candidate/edge_link/central_net.py'
build('step4A_clock_trace', {
    REP: [
        ('import argparse\nimport sys\n', 'import argparse\nimport json\nimport os\nimport sys\n'),
        ('class Reporter(Node):\n', '''# [계측] D5_CLOCK_TRACE=1일 때만 단계별 시각을 남긴다. 판정·발행 내용은 바꾸지 않는다. 키·서명 값은 기록하지 않는다.
# t_wall은 다른 로그와 맞추는 용도, t_mono는 같은 PC의 패킷·감시 기록과 간격을 재는 용도다(단위 s).
TRACE = os.environ.get('D5_CLOCK_TRACE') == '1'


def trace(stage, **data):
    if TRACE:
        print('edge_clock: TRACE ' + json.dumps({'stage': stage, 't_wall': time.time(), 't_mono': time.monotonic(), **data}), flush=True)


class Reporter(Node):
'''),
        ('    def flush(self):\n        with self.lock:\n', '''    def trace_match(self):
        """[계측] 상대 구독자가 처음 맺어진 시각(=이 발행자의 표본이 전달될 수 있는 첫 시점). 20 Hz로 보므로 해상도는 50 ms."""
        for name, pub in (('health', self.health_pub), ('probe_resp', self.resp_pub)):
            if name not in self.traced and pub.get_subscription_count() > 0:
                self.traced.add(name)
                trace('matched_' + name, session=self.session_id[:8])

    def flush(self):
        if TRACE:
            self.trace_match()
        with self.lock:
'''),
        ('        self.seq += 1\n        self.health_pub.publish(', '''        self.seq += 1
        if TRACE and 'health' in self.traced and 'first_matched_publish' not in self.traced:
            self.traced.add('first_matched_publish')
            trace('first_matched_publish', seq=self.seq, session=self.session_id[:8])
        self.health_pub.publish('''),
        ('        self.pending = None\n', '        self.pending = None\n        self.traced = set()                                # [계측] 이미 기록한 단계\n'),
        ("    startup_guard.arm('edge_clock')\n", "    trace('process_main')\n    startup_guard.arm('edge_clock')\n"),
        ('    startup_guard.ready()\n', "    startup_guard.ready()\n    trace('node_ready', session=node.session_id[:8])\n"),
    ],
    NET: [
        ("            self.create_subscription(String, '/edge/clock_health', lambda m: self.clock.on_edge_health(m.data), cqos)\n"
         "            self.create_subscription(String, '/edge/clock_probe_resp', lambda m: self.clock.on_probe_reply(m.data), cqos)\n",
         "            # [계측] D5_CLOCK_TRACE=1이면 수신·그래프·래치 시각을 events에 남긴다. 감시기에 넘기는 데이터는 그대로다.\n"
         "            self.trace_on = os.environ.get('D5_CLOCK_TRACE') == '1'\n"
         "            self.trace_sessions, self.trace_probe_seqs, self.trace_graph = set(), set(), {}\n"
         "            self.create_subscription(String, '/edge/clock_health', lambda m: self.on_clock_health(m.data), cqos)\n"
         "            self.create_subscription(String, '/edge/clock_probe_resp', lambda m: self.on_clock_probe(m.data), cqos)\n"),
        ('    def clock_ok(self):\n', '''    # ---- [계측] 시계 증거의 수신 시각 ----
    @staticmethod
    def trace_field(data, key):
        try:
            return json.loads(data).get(key) if len(data) <= 4000 else None
        except (ValueError, AttributeError):
            return None

    def on_clock_health(self, data):
        if self.trace_on:
            sid = str(self.trace_field(data, 'session_id'))[:8]       # 세션 ID는 무작위 식별자(비밀 아님). 앞 8자만
            if sid not in self.trace_sessions and len(self.trace_sessions) < 16:
                self.trace_sessions.add(sid)
                self.event('trace_health_first', session=sid)         # 서명 확인 **전**의 첫 수신 시각
        before = self.clock.monitor.latched_fault
        self.clock.on_edge_health(data)
        if self.trace_on and self.clock.monitor.latched_fault != before:
            self.event('trace_monitor_latch', reason=self.clock.monitor.latched_fault, via='health')

    def on_clock_probe(self, data):
        if self.trace_on:
            seq = self.trace_field(data, 'seq')
            if type(seq) is int:
                if seq in self.trace_probe_seqs:                      # 한 요청에 두 번째 응답 = 응답자가 둘
                    self.event('trace_probe_second_reply', seq=seq)
                self.trace_probe_seqs.add(seq)
        before = self.clock.monitor.latched_fault
        self.clock.on_probe_reply(data)
        if self.trace_on and self.clock.monitor.latched_fault != before:
            self.event('trace_monitor_latch', reason=self.clock.monitor.latched_fault, via='probe')

    def clock_ok(self):
'''),
        ("        if self.clock is None:\n            return\n        probe = self.clock.due_probe()",
         "        if self.clock is None:\n            return\n"
         "        if self.trace_on:                              # [계측] ROS 그래프에 발행자가 반영된 시각(100 Hz, 해상도 10 ms)\n"
         "            for topic in ('/edge/clock_health', '/edge/clock_probe_resp'):\n"
         "                n = self.count_publishers(topic)\n"
         "                if self.trace_graph.get(topic) != n:\n"
         "                    self.trace_graph[topic] = n\n"
         "                    self.event('trace_graph', topic=topic, publishers=n)\n"
         "        probe = self.clock.due_probe()"),
    ],
})

# ───────────────────────── 4B: 원인 통제 실험(Central 참가자의 공지 주기) ─────────────────────────
build('step4B_announce_experiment', {
    'security/static_peer_xml.py': [
        ("Path(out).write_text('''", """# [실험] LINK_ANNOUNCE_MS: 이 프로파일 참가자의 SPDP 주기 공지 간격[ms]. 0·미지정이면 Fast DDS 기본(3000 ms).
# 원인 확인용이며 운용값이 아니다. 너무 짧거나 긴 값은 거부한다.
announce = int(os.environ.get('LINK_ANNOUNCE_MS', '0') or 0)
if announce and not 100 <= announce <= 10000:
    sys.exit('LINK_ANNOUNCE_MS out of range 100..10000')
disc = ('<discovery_config><leaseAnnouncement><sec>%d</sec><nanosec>%d</nanosec></leaseAnnouncement></discovery_config>'
        % (announce // 1000, (announce % 1000) * 1000000)) if announce else ''
Path(out).write_text('''"""),
        ('<builtin><initialPeersList>%s</initialPeersList></builtin>%s', '<builtin>%s<initialPeersList>%s</initialPeersList></builtin>%s'),
        ("size, shm_desc, shm_use, locators, prop(part_max)", "size, shm_desc, shm_use, disc, locators, prop(part_max)"),
    ],
    'tests/vnet/run_vnet.sh': [
        ('NET_LINK_ENV=("${LINK_ENV[@]}")\n', '''NET_LINK_ENV=("${LINK_ENV[@]}")
# [실험] D5_NET_ANNOUNCE_MS: central_net 참가자만 SPDP 주기 공지 간격을 바꾼다. 생성한 XML은 실행 폴더에 남아 근거가 된다.
if [ -n "${D5_NET_ANNOUNCE_MS:-}" ] && [ "$LINKMODE" = static ]; then
  LINK_ANNOUNCE_MS="$D5_NET_ANNOUNCE_MS" LINK_UNLIMITED=/mock_cam/depth/image_raw,/camera/depth/points python3 -I "$EXP/security/static_peer_xml.py" "$OUT/link_static_peers_net.xml" 1200 0 10.77.0.1 10.77.0.2 > /dev/null || { echo "net announce profile failed"; exit 2; }
  NET_LINK_ENV=(ROS_DOMAIN_ID=220 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$OUT/link_static_peers_net.xml")
fi
'''),
    ],
})

# ───────────────────────── 4C: 고정된 보고기의 증거만 사용(프로브 응답에 Edge 세션 결속) ─────────────────────────
build('step4C_probe_session_pin', {
    'candidate/clock_sync/clock_link.py': [
        ('                t2_raw_ns: Optional[int] = None, raw_bias_ns: int = 0) -> Optional[str]:\n',
         '                t2_raw_ns: Optional[int] = None, raw_bias_ns: int = 0, session_id: Optional[str] = None) -> Optional[str]:\n'),
        ("            'boot_id': boot_id, 't2_e_wall_ns': t2_wall_ns + bias_ns, 't2_e_mono_ns': t2_mono_ns}\n",
         "            'boot_id': boot_id, 't2_e_wall_ns': t2_wall_ns + bias_ns, 't2_e_mono_ns': t2_mono_ns}\n"
         "    if session_id is not None:\n"
         "        body['session_id'] = session_id                # 어느 보고기 실행의 응답인지(HMAC 서명 범위 안)\n"),
        ('        self._edge(data, lambda d: self.monitor.on_probe_reply(d, rx_mono, rx_wall + self.bias_ns))\n',
         '''
        def apply(d):
            ok, why = self._pin_probe(d)
            return self.monitor.on_probe_reply(d, rx_mono, rx_wall + self.bias_ns) if ok else why
        self._edge(data, apply)

    def _pin_probe(self, d) -> Tuple[bool, Optional[str]]:
        """프로브 응답은 **상태 보고로 고정된 Edge 세션**의 것만 감시기에 넘긴다. (잠금 안에서 호출된다.)

        왜: 상태 보고에는 session_id가 있어 두 번째 보고기가 래치되지만, 프로브 응답에는 없어서 먼저 도착한 쪽의 시각이 오차 계산에
        쓰였다. 발견 순서나 지연과 무관하게 다른 세션의 증거를 쓰지 않는다. 감지 시한을 줄이는 변경은 아니다.
        서명·대상이 맞지 않는 응답은 여기서 판단하지 않고 감시기의 기존 거부 사유에 맡긴다(서명 없는 메시지는 래치를 걸 수 없다).
        """
        if (not verify_clock_health_hmac(d, self.key) or d.get('robot_id') != self.robot_id
                or d.get('central_session_id') != self.session_id):
            return True, None
        pinned = self.monitor.edge_sample
        if pinned is None:
            return False, 'PROBE_NO_EDGE_SESSION'              # 상태 보고 전의 응답은 쓰지 않는다(다음 주기에 다시 묻는다)
        if d.get('session_id') != pinned.session_id:
            return False, self.monitor._latch('EDGE_SESSION_CHANGED')
        return True, None
'''),
    ],
    REP: [
        ('        reply = clock_link.probe_reply(m.data, self.robot_id, self.boot_id, bias, self.key, t2_mono, t2_wall, t2_raw, raw_bias)\n',
         '        reply = clock_link.probe_reply(m.data, self.robot_id, self.boot_id, bias, self.key, t2_mono, t2_wall, t2_raw, raw_bias,\n'
         '                                       session_id=self.session_id)\n'),
    ],
    'tests/test_clock_link.py': [
        ("            r = clock_link.probe_reply(probe, 'limo-01', 'boot-e', self.bias, self.key, time.monotonic_ns(), time.time_ns())\n",
         "            r = clock_link.probe_reply(probe, 'limo-01', 'boot-e', self.bias, self.key, time.monotonic_ns(), time.time_ns(),\n"
         "                                       session_id=self.session)\n"),
        ('class KeyAndSourceTest(unittest.TestCase):\n', '''class ProbeSessionPinTest(ChainBase):
    """프로브 응답의 Edge 세션 결속. 상태 보고보다 응답이 먼저 와도 다른 세션의 증거를 쓰지 않는다."""

    def reply(self, session, key=None):
        self.mon._next_probe = 0.0
        probe = self.mon.due_probe()
        return clock_link.probe_reply(probe, 'limo-01', 'boot-e', 0, key or self.key, time.monotonic_ns(), time.time_ns(),
                                      session_id=session)

    def test_other_session_probe_reply_latches_before_any_second_health(self):
        self.up()
        before = self.mon.monitor.last_probe
        self.mon.on_probe_reply(self.reply('second-session'))
        self.assertTrue(self.spin(2.0, lambda: not self.gate.ok))
        self.assertEqual(self.gate.reason, 'EDGE_SESSION_CHANGED')
        self.assertIsNotNone(before)

    def test_probe_reply_without_session_latches(self):
        self.up()
        self.mon.on_probe_reply(self.reply(None))
        self.assertTrue(self.spin(2.0, lambda: not self.gate.ok))
        self.assertEqual(self.gate.reason, 'EDGE_SESSION_CHANGED')

    def test_wrong_key_other_session_does_not_latch(self):
        self.up()
        r = self.reply('second-session')
        forged = json.loads(r)
        forged['hmac_hex'] = '0' * 64
        self.mon.on_probe_reply(json.dumps(forged))
        self.spin(1.0)
        self.assertTrue(self.gate.ok, self.gate.reason)
        self.assertIn('PROBE_AUTH_FAILED', self.mon.rejects())

    def test_probe_reply_before_first_health_is_not_used(self):
        self.start()
        self.mon.on_probe_reply(self.reply('early-session'))
        self.assertIsNone(self.mon.monitor.last_probe)
        self.assertIsNone(self.mon.monitor.latched_fault)
        self.assertIn('PROBE_NO_EDGE_SESSION', self.mon.rejects())


class KeyAndSourceTest(unittest.TestCase):
'''),
    ],
})

# ───────────────────────── 4D: Edge 쪽 승인 상태 관측(centralkill의 불확실 구간) ─────────────────────────
build('step4D_edge_approval_record', {
    'security/link_roles.py': [
        ("                                '/cmd_vel_raw', '/fleet/nav_cmd_vel', '/cmd_vel_locked', HB]},\n",
         "                                '/cmd_vel_raw', '/fleet/nav_cmd_vel', '/cmd_vel_locked', HB,\n"
         "                                '/edge/heartbeat']},                    # 시험 관측: Edge의 승인 상태(구독만)\n"),
    ],
    'tests/vnet/wd_observer.py': [
        ('from geometry_msgs.msg import Twist\n', 'from geometry_msgs.msg import Twist\nfrom limo_dist_msgs.msg import EdgeHeartbeat\n'),
        ('from rclpy.node import Node\n', 'from rclpy.node import Node\nfrom rclpy.qos import QoSProfile, ReliabilityPolicy\n'),
        ("    def graph():\n", """    # Edge Command Gate가 스스로 보고하는 승인 상태. Central 게이트가 죽어도 남는 기록이다(수신 시각 기준).
    n.create_subscription(EdgeHeartbeat, '/edge/heartbeat',
                          lambda m: rec('edge_auth', state=str(m.state), approved=bool(m.approved), approval_epoch=int(m.approval_epoch),
                                        fault_epoch=int(m.fault_epoch), generation=int(m.generation)),
                          QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))

    def graph():
"""),
    ],
    'analysis/timeline_check.py': [
        ("        count, first, worst = classify(gate, refusals, rows)\n",
         "        count, first, worst = classify(gate, refusals, rows)\n"
         "        edge = edge_view(run, refusals, rows)           # 별도 열. 아래 verdict(PASS 판단)는 바꾸지 않는다\n"),
        ("        extra = ' '.join('%s@+%.2fs(%s)' % (k, t - base, why) for k, (t, why) in sorted(first.items()))\n",
         "        extra = ' '.join('%s@+%.2fs(%s)' % (k, t - base, why) for k, (t, why) in sorted(first.items())) + ' ' + edge\n"),
        ('def main():\n', '''def edge_view(run, refusals, rows):
    """Edge 승인 기록(wd.jsonl의 edge_auth)에 같은 규칙을 적용한 참고 판정. 기록이 없으면 'edge=NO_RECORDS'."""
    try:
        edge = [(d['t'], d.get('approved') is True)
                for d in map(json.loads, open(run / 'wd.jsonl')) if d.get('kind') == 'edge_auth']
    except (OSError, ValueError, KeyError):
        edge = []
    if not edge:
        return 'edge=NO_RECORDS'
    c = classify(edge, refusals, rows)[0]
    return 'edge=%s(uncertain=%d,violation=%d)' % (
        'VIOLATION' if c['VIOLATION'] else 'UNCERTAIN' if c['UNCERTAIN'] else 'CLEAR', c['UNCERTAIN'], c['VIOLATION'])


def main():
'''),
    ],
})

# ───────────────────────── 4E: 남은 회귀와 G4(새 파일) ─────────────────────────
SH = '''#!/usr/bin/env bash
# f4에서 실행되지 않은 13개 + 추가 Fleet 1개. 중단 조건·판정 도구는 sp1_regression.sh와 같다(완화 없음).
# 주의: 이 실행이 모두 통과해도 f4 전체 회귀가 통과한 것이 **아니다**(f4-clk-second의 FAIL은 남는다). 진단 범위를 채우는 용도다.
# 순서: 감지 시한 초과 가능성이 알려진 sensordup을 뒤에 둬, 앞의 12개 결과가 중단에 가려지지 않게 한다.
# 사용: sp1_regression_remaining.sh <새 접두사> <후보 해시 파일>
cd "$(dirname "$0")/.." || exit 2
P="${1:?새 접두사}"; BASE="${2:?후보 해시 파일(후보 최상위 기준)}"
abort() { echo "REGRESSION_ABORTED run=$1 reason=$2 code=$3 $(date -Is)"; exit "$3"; }
go() {
  local id="$P-$1" scen="$2"; shift 2
  [ -e "runs/$id" ] && abort "$id" "run ID already exists" 26
  local tid
  for try in 0 1 2 3 4 5 6 7; do
    tid="$id"; [ "$try" != 0 ] && tid="$id-t$try"
    analysis/vrun.sh "$tid" "$scen" none "$@"
    if grep -q '시작하지 않음' "runs/$tid.console.log" 2>/dev/null; then echo "RESOURCE_BUSY $tid"; sleep 60; continue; fi
    break
  done
  grep -q '시작하지 않음' "runs/$tid.console.log" 2>/dev/null && abort "$tid" "bench lock busy after retries" 27
  python3 -I -B analysis/regress_gate.py "runs/$tid" "$BASE" || abort "$tid" "gate" "$?"
}
go clk-forged clk_forged
go replay replay
go delayed delayed
go authz-out authz D5_ACL_LABELS=unauth,otherca,monitor
go authz-central authz D5_ACL_LABELS=codec,central
for b in central_plain central_missing gate_missing clock_missing; do go "failclosed-$b" failclosed "D5_SEC_BREAK=$b" D5_WD=0; done
go fleet fleet
go func-shm func D5_SHM=1
go recover recover
go clk-sensordup clk_sensordup
go b-fleet fleet
echo "REGRESSION_REMAINING_DONE $(date -Is)"
'''
build('step4E_remaining_regression', {}, new_files=[('analysis/sp1_regression_remaining.sh', SH)])
