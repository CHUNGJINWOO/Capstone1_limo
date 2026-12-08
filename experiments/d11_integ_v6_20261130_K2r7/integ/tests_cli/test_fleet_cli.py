"""[Claude-04] 운영 CLI(integ/field/fleet_cli.py) 시험. ROS·게이트 코드·실차를 실행하지 않는다.

  Halt*, Watch*  : 가짜 API·가짜 시계로 정지 절차와 감시 조건 판정
  RealServer*    : 실제 Fleet 서버(HTTP·인증·SQLite, 빈 loopback 포트) + 모의 Agent·게이트 + CLI 별도 프로세스와 실제 신호
모의 게이트의 PASS는 CLI와 서버 계약의 근거이며 로봇 정지의 근거가 아니다.
"""
import copy
import json
import os
import queue
import select
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for part in ('server', 'rmf_adapter'):
    sys.path.insert(0, str(ROOT / 'candidate' / 'fleet_control' / part))
sys.path.insert(0, str(ROOT / 'integ' / 'field'))
import fleet_cli as cli  # noqa: E402
from limo_rmf_adapter.mission_client import MissionApiError, MissionApiUnavailable  # noqa: E402

CLI = ROOT / 'integ' / 'field' / 'fleet_cli.py'


# ================================================================ 가짜 API
class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


class Out(list):
    dead = False

    def __call__(self, text):
        self.append(text)

    def text(self):
        return '\n'.join(self)


class FakeApi:
    def __init__(self, armed=True, mapping='RUNNING'):
        self.gate = {'armed': armed, 'mapping': mapping, 'state': 'IDLE', 'active': None}
        self.central = 'ONLINE'
        self.role = 'admin'
        self.lease_state = None
        self.epoch = 7
        self.calls = []                 # 보낸 운영 요청 이름
        self.lease_calls = []
        self.down = False               # 서버 응답 없음
        self.fail = {}                  # op -> [예외, ...] (차례로 한 번씩)
        self.status = {}                # command_id -> 상태
        self.apply = True               # 가짜 게이트가 요청을 반영하는가
        self.reject_disarm = 0

    def _check(self):
        if self.down:
            raise MissionApiUnavailable('down')

    def get_me(self):
        self._check()
        return {'name': 'admin', 'role': self.role}

    def get_robot(self, rid):
        self._check()
        return {'robot_id': rid, 'online': True, 'lease': copy.deepcopy(self.lease_state), 'state_age_s': 0.1,
                'distributed': {'central': self.central, 'edge': 'ONLINE', 'goal_gate_connected': True, 'goal_gate': dict(self.gate),
                                'map_id': 'slam-x', 'map_version': 'live', 'sensors': {}, 'block_reasons': []}}

    def lease(self, rid, action, ttl_s=None, note=''):
        self._check()
        self.lease_calls.append(action)
        errors = self.fail.get('lease_' + action)
        if errors:
            raise errors.pop(0)
        if action in ('acquire', 'renew'):
            if action == 'renew' and not self.lease_state:
                raise MissionApiError(409, 'lock_not_held', '')
            self.lease_state = {'owner': 'admin', 'epoch': self.epoch, 'lease_id': 'lease_%d' % self.epoch}
            return dict(self.lease_state)
        self.lease_state = None
        return {'released': True}

    def get_lease(self, rid):
        self._check()
        return copy.deepcopy(self.lease_state)

    def op(self, rid, op, **extra):
        self._check()
        self.calls.append(op)
        self.last_extra = extra
        errors = self.fail.get(op)
        if errors:
            raise errors.pop(0)
        cid = 'c_%012d' % len(self.status)
        self.status[cid] = 'SUCCEEDED'
        if op == 'disarm' and self.reject_disarm:
            self.reject_disarm -= 1
            self.status[cid] = 'REJECTED'
        elif self.apply:
            if op == 'disarm':
                self.gate['armed'] = False
            elif op == 'mapping_pause' and self.gate['mapping'] == 'RUNNING':
                self.gate['mapping'] = 'PAUSED'
            elif op == 'arm':
                self.gate['armed'] = True
            elif op in ('mapping_start', 'mapping_resume'):
                self.gate['mapping'] = 'RUNNING'
        return {'command_id': cid}

    def op_view(self, rid, cid):
        self._check()
        return {'command_id': cid, 'status': self.status[cid], 'detail': ''}

    def list_missions(self, rid, limit=100):
        self._check()
        return []


class HaltRules(unittest.TestCase):
    def run_halt(self, api):
        clock, out = Clock(), Out()
        start = clock.t
        result = cli.halt(api, 'R', out, cli.Journal(), clock, clock.sleep)
        return result, out, clock.t - start

    def test_pause_then_disarm_then_confirm_only_after_stable_evidence(self):
        api = FakeApi()
        ok, out, took = self.run_halt(api)
        self.assertTrue(ok, out.text())
        self.assertEqual(api.calls, ['mapping_pause', 'disarm'])
        self.assertGreaterEqual(took, cli.HALT_STABLE_S)

    def test_accepted_requests_without_gate_evidence_are_not_a_stop(self):
        api = FakeApi()
        api.apply = False
        ok, out, took = self.run_halt(api)
        self.assertFalse(ok)
        self.assertIn(cli.PHYSICAL, out.text())
        self.assertGreaterEqual(took, cli.HALT_DEADLINE_S)

    def test_old_central_report_is_not_evidence(self):
        api = FakeApi(armed=False, mapping='PAUSED')
        api.central = 'STALE'
        ok, out, _ = self.run_halt(api)
        self.assertFalse(ok, out.text())

    def test_pause_requested_is_not_stopped_and_pause_is_not_repeated(self):
        api = FakeApi(mapping='PAUSE_REQUESTED')
        ok, _, _ = self.run_halt(api)
        self.assertFalse(ok)
        self.assertEqual(api.calls.count('mapping_pause'), 1)

    def test_active_goal_is_not_stopped(self):
        api = FakeApi()
        api.gate['active'] = {'request_id': 'x'}
        self.assertFalse(self.run_halt(api)[0])

    def test_server_down_keeps_trying_then_reports_unconfirmed(self):
        api = FakeApi()
        api.down = True
        ok, out, took = self.run_halt(api)
        self.assertFalse(ok)
        self.assertIn(cli.PHYSICAL, out.text())
        self.assertGreaterEqual(took, cli.HALT_DEADLINE_S)

    def test_central_offline_then_recovered(self):
        api = FakeApi()
        api.fail = {op: [MissionApiError(409, 'central_offline', '')] * 3 for op in ('mapping_pause', 'disarm')}
        ok, out, _ = self.run_halt(api)
        self.assertTrue(ok, out.text())
        self.assertEqual(api.calls.count('disarm'), 4)

    def test_refused_pause_does_not_block_disarm(self):
        api = FakeApi(mapping='IDLE')
        api.fail = {'mapping_pause': [MissionApiError(409, 'something', '')]}
        ok, out, _ = self.run_halt(api)
        self.assertTrue(ok, out.text())
        self.assertIn('disarm', api.calls)

    def test_rejected_disarm_is_sent_again(self):
        api = FakeApi()
        api.reject_disarm = 1
        ok, out, _ = self.run_halt(api)
        self.assertTrue(ok, out.text())
        self.assertEqual(api.calls.count('disarm'), 2)

    def test_auth_refusal_is_not_retried(self):
        api = FakeApi()
        api.fail = {'mapping_pause': [MissionApiError(401, 'unauthorized', '')]}
        ok, out, _ = self.run_halt(api)
        self.assertFalse(ok)
        self.assertEqual(api.calls, ['mapping_pause'])


class WatchRules(unittest.TestCase):
    def session(self, armed=False, mapping='IDLE', **kw):
        api, clock, out = FakeApi(armed, mapping), Clock(), Out()
        s = cli.Session(api, 'R', out, ttl=60, presence=120, clock=clock, sleep=clock.sleep, **kw)
        self.assertIsNone(s.start(), out.text())
        return s, api, clock, out

    def run_for(self, s, clock, seconds, press=None):
        for i in range(int(seconds / 0.5)):
            clock.t += 0.5
            if press and i % int(press / 0.5) == 0:
                s.handle('')
            s.tick()
            if s.reason:
                return

    def test_no_input_trips_after_warning_and_stops(self):
        s, api, clock, out = self.session()
        s.handle('arm'); s.handle('y'); s.handle('start'); s.handle('y')
        self.run_for(s, clock, 200)
        self.assertEqual(s.reason, 'PRESENCE_TIMEOUT')
        self.assertIn('운영자 확인 필요', out.text())
        self.assertEqual(s.finish(), cli.EXIT_TRIPPED)
        self.assertEqual(api.calls[-2:], ['mapping_pause', 'disarm'])
        self.assertEqual(api.lease_calls[-1], 'release')

    def test_operator_input_keeps_session_and_lease_is_renewed(self):
        s, api, clock, _ = self.session()
        self.run_for(s, clock, 400, press=60)
        self.assertIsNone(s.reason)
        self.assertGreaterEqual(api.lease_calls.count('renew'), 20)

    def test_lease_taken_by_other_trips_and_is_not_released(self):
        s, api, clock, _ = self.session()
        s.handle('arm'); s.handle('y')
        api.lease_state = {'owner': 'rmf-R', 'epoch': 8}
        self.run_for(s, clock, 3)
        self.assertTrue(s.reason.startswith('LEASE_LOST'), s.reason)
        self.assertEqual(s.finish(), cli.EXIT_TRIPPED)
        self.assertNotIn('release', api.lease_calls)
        self.assertIn('disarm', api.calls)

    def test_new_epoch_or_expired_lease_trips(self):
        for change in ('epoch', 'expired'):
            with self.subTest(change):
                s, api, clock, _ = self.session()
                if change == 'epoch':
                    api.epoch = 9
                else:
                    api.lease_state = None
                self.run_for(s, clock, 20)
                self.assertTrue(s.reason.startswith('LEASE_LOST'), s.reason)

    def test_silent_server_trips_and_unconfirmed_keeps_lease(self):
        s, api, clock, out = self.session()
        s.handle('arm'); s.handle('y')
        api.down = True
        start = clock.t
        self.run_for(s, clock, 30)
        self.assertEqual(s.reason, 'SERVER_UNREACHABLE')
        self.assertLessEqual(clock.t - start, cli.SERVER_LOST_S + 1.0)
        self.assertEqual(s.finish(), cli.EXIT_UNCONFIRMED)
        self.assertIn(cli.PHYSICAL, out.text())
        self.assertNotIn('release', api.lease_calls)

    def test_moving_command_needs_y_and_stop_is_not_swallowed(self):
        s, api, _, _ = self.session()
        s.handle('start')
        self.assertEqual(api.calls, [])
        s.handle('pause')
        self.assertEqual(api.calls, ['mapping_pause'])
        s.handle('resume'); s.handle('yes')
        self.assertEqual(api.calls, ['mapping_pause'])
        s.handle('arm'); s.handle('y')
        self.assertEqual(api.calls[-1], 'arm')
        self.assertEqual(api.last_extra, {'lease_epoch': 7})
        s.handle('disarm')
        self.assertEqual((api.calls[-1], api.last_extra), ('disarm', {}))

    def test_nothing_is_opened_after_a_trip(self):
        s, api, _, _ = self.session()
        s.handle('start')
        s.trigger('SIGNAL:SIGHUP')
        s.handle('y'); s.handle('arm'); s.handle('y')
        self.assertEqual(api.calls, [])

    def test_quit_without_opening_sends_no_stop(self):
        s, api, _, _ = self.session()
        s.handle('quit')
        self.assertEqual(s.finish(), cli.EXIT_OK)
        self.assertEqual(api.calls, [])
        self.assertEqual(api.lease_calls[-1], 'release')

    def test_lost_reply_still_counts_as_opened(self):
        s, api, _, out = self.session()
        api.fail = {'arm': [MissionApiUnavailable('timeout')]}
        s.handle('arm'); s.handle('y')
        self.assertIn('결과 불명', out.text())
        s.handle('quit')
        self.assertEqual(s.finish(), cli.EXIT_OK)
        self.assertEqual(api.calls, ['arm', 'mapping_pause', 'disarm'])

    def test_dead_output_trips(self):
        s, _, clock, out = self.session()
        out.dead = True
        self.run_for(s, clock, 1)
        self.assertEqual(s.reason, 'OUTPUT_LOST')

    def test_only_admin_and_leftover_state_is_stopped_first(self):
        api, clock, out = FakeApi(), Clock(), Out()
        api.role = 'operator'
        self.assertEqual(cli.Session(api, 'R', out, clock=clock, sleep=clock.sleep).start(), cli.EXIT_USAGE)
        self.assertEqual((api.calls, api.lease_calls), ([], []))
        s, api, _, _ = self.session(armed=True, mapping='RUNNING')
        self.assertEqual(api.calls, ['mapping_pause', 'disarm'])
        api, clock, out = FakeApi(), Clock(), Out()
        api.apply = False
        self.assertEqual(cli.Session(api, 'R', out, clock=clock, sleep=clock.sleep).start(), cli.EXIT_UNCONFIRMED)


class Arguments(unittest.TestCase):
    def test_only_loopback_server_and_bounded_session(self):
        base = ['--token-file', 'x', '--robot-id', 'R']
        for argv in (['--server', 'http://TAILSCALE_IP:18480'] + base + ['status'], ['--server', 'https://example.com'] + base + ['status'],
                     ['--server', 'http://127.0.0.1.evil:1'] + base + ['status'], base + ['session', '--presence', '5000'],
                     base + ['session', '--ttl', '300'], base + ['cancel', 'bad'], base + ['start']):
            with self.subTest(argv=argv):
                p = subprocess.run([sys.executable, '-I', str(CLI), *argv], capture_output=True, text=True, timeout=10)
                self.assertEqual(p.returncode, cli.EXIT_USAGE, p.stdout + p.stderr)

    def test_open_token_file_is_refused(self):
        with tempfile.NamedTemporaryFile() as f:
            os.chmod(f.name, 0o644)
            p = subprocess.run([sys.executable, '-I', str(CLI), '--token-file', f.name, '--robot-id', 'R', 'status'],
                               capture_output=True, text=True, timeout=10)
        self.assertEqual(p.returncode, cli.EXIT_USAGE, p.stdout)


# ================================================================ 실제 서버 + 모의 Agent·게이트
class MockAgent(threading.Thread):
    """state를 보내고 받은 distributed_op를 모의 게이트에 반영한다. pause는 0.6 s 뒤에야 PAUSED(정지 확인 지연 모사)."""

    def __init__(self, fleet):
        super().__init__(daemon=True)
        self.f, self.stop_evt = fleet, threading.Event()
        self.gate = {'state': 'IDLE', 'armed': False, 'arm_id': None, 'mapping': 'IDLE', 'block_reasons': [],
                     'drive_authority': False, 'active': None}
        self.ops, self.seq, self.pause_at, self.pausing = [], 0, None, []

    def ack(self, cid, status):
        self.f.ack_command('R', cid, status, 'mock', agent_boot_id='a1')

    def step(self):
        if self.pause_at and time.monotonic() >= self.pause_at:
            self.gate['mapping'], self.pause_at = 'PAUSED', None
            for cid in self.pausing:
                self.ack(cid, 'SUCCEEDED')
            self.pausing = []
        self.seq += 1
        central = {'connected': True, 'report_age_s': 0, 'central_session': 'cs-1', 'map_id': 'slam-cs-1', 'map_version': 'live',
                   'localization': 'CONFIRMED', 'slam': 'LIVE', 'goal_gate': copy.deepcopy(self.gate)}
        edge = {'connected': True, 'report_age_s': 0, 'session_id': 'es-1', 'boot_id': 'eb-1', 'epoch': 3, 'sensors': {}}
        state = {'mode': 'simulation', 'simulated': True, 'distributed': {'edge': edge, 'central': central},
                 'execution': {'active': None, 'pending_cancel_ids': [], 'nav2_goals': {'known': True, 'publishers': 1, 'active_count': 0}}}
        reply = self.f.ingest_state('R', self.seq, state, 'a1')
        for c in reply.get('commands', []):
            if c['type'] != 'distributed_op' or any(c['command_id'] == x[1] for x in self.ops):
                continue
            payload = c.get('payload') or json.loads(c.get('payload_json', '{}'))
            op, cid = payload['op'], c['command_id']
            self.ops.append((op, cid))
            self.ack(cid, 'ACCEPTED')
            result = 'SUCCEEDED'
            if op == 'arm':
                self.gate.update(armed=True, arm_id='arm-1')
            elif op == 'disarm':
                if self.gate['mapping'] == 'RUNNING':
                    self.gate['mapping'], self.pause_at = 'PAUSE_REQUESTED', time.monotonic() + 0.6
                self.gate.update(armed=False, arm_id=None)
            elif op in ('mapping_start', 'mapping_resume'):
                if self.gate['armed']:
                    self.gate['mapping'] = 'RUNNING'
                else:
                    result = 'FAILED'
            elif op == 'mapping_pause':
                if self.gate['mapping'] in ('RUNNING', 'PAUSE_REQUESTED'):
                    self.gate['mapping'], self.pause_at = 'PAUSE_REQUESTED', time.monotonic() + 0.6
                    self.pausing.append(cid)
                    continue
                result = 'FAILED'
            elif op == 'mapping_stop':
                self.gate['mapping'], self.pause_at = 'STOPPED', None
            self.ack(cid, result)

    def run(self):
        while not self.stop_evt.is_set():
            self.step()
            self.stop_evt.wait(0.2)


class RealServer(unittest.TestCase):
    def setUp(self):
        from fleet_server.__main__ import Cfg
        from fleet_server.auth import Auth, init_tokens
        from fleet_server.db import DB
        from fleet_server.http_api import Servers
        from fleet_server.map_registry import MapRegistry
        from fleet_server.service import Fleet
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp, True)
        init_tokens(self.tmp, self.tmp + '/secrets', ['R'])
        self.reg = MapRegistry(self.tmp + '/map_registry.db', self.tmp + '/map_store')
        self.f = Fleet(DB(self.tmp + '/fleet.db'), Cfg(distributed_d4=True, central_goal_gate=True))
        self.srv = Servers(self.f, Auth(self.tmp), ['127.0.0.1'], 0, map_registry=self.reg)
        self.url = 'http://127.0.0.1:%d' % self.srv.srvs[0].server_address[1]
        now = time.time()
        self.f.robots['R'] = {'robot_id': 'R', 'online': True, 'reconciled': True, 'state_ts': now, 'last_seen': now, 'first_seen': now,
                              'agent': {'boot_id': 'a1', 'protocol_version': 2, 'safety_contract_version': 1}, 'state': {},
                              'map_version': None, 'map_meta': None}
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        self.agent = MockAgent(self.f)
        self.agent.step()
        self.agent.start()
        self.procs = []

    def tearDown(self):
        for p in self.procs:
            if p.poll() is None:
                p.kill()
                p.wait(5)
        self.agent.stop_evt.set(); self.agent.join(3)
        self.srv.stop_evt.set(); time.sleep(1.2)
        self.reg.close()

    def argv(self, *rest, token='admin'):
        return [sys.executable, '-I', str(CLI), '--server', self.url, '--token-file', '%s/secrets/%s.token' % (self.tmp, token),
                '--robot-id', 'R', '--log-dir', self.tmp + '/clilog', *rest]

    def cli(self, *rest, token='admin', **kw):
        return subprocess.run(self.argv(*rest, token=token), capture_output=True, text=True, timeout=60, **kw)

    def session(self):
        env = dict(os.environ, XDG_RUNTIME_DIR=self.tmp)
        p = subprocess.Popen(self.argv('session'), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env,
                             start_new_session=True)
        self.procs.append(p)
        p.lines, p.q = [], queue.Queue()

        def read():
            for line in iter(p.stdout.readline, b''):
                p.q.put(line.decode('utf-8', 'replace').rstrip('\n'))
        p.reader = threading.Thread(target=read, daemon=True)
        p.reader.start()
        self.expect(p, '감시 세션 시작')
        return p

    def expect(self, p, text, timeout=20):
        end = time.time() + timeout
        while time.time() < end:
            try:
                line = p.q.get(timeout=0.2)
            except queue.Empty:
                continue
            p.lines.append(line)
            if text in line:
                return line
        self.fail('출력에 없음: %r\n%s' % (text, '\n'.join(p.lines[-40:])))

    def send(self, p, line):
        p.stdin.write((line + '\n').encode()); p.stdin.flush()

    def wait_for(self, fn, timeout=20):
        end = time.time() + timeout
        while time.time() < end:
            if fn():
                return True
            time.sleep(0.1)
        return False

    def mapping_running(self):
        p = self.session()
        self.send(p, 'arm'); self.send(p, 'y')
        self.assertTrue(self.wait_for(lambda: self.agent.gate['armed']), self.agent.ops)
        self.expect(p, 'arm → SUCCEEDED')
        self.send(p, 'start'); self.send(p, 'y')
        self.expect(p, 'start → SUCCEEDED')
        self.assertEqual(self.agent.gate['mapping'], 'RUNNING')
        return p

    def finished(self, p, code):
        self.assertEqual(p.wait(60), code, '\n'.join(p.lines + list(p.q.queue)))
        p.reader.join(3)
        while not p.q.empty():
            p.lines.append(p.q.get())

    def assert_stopped(self):
        names = [op for op, _ in self.agent.ops]
        after = names[names.index('mapping_start') + 1:]
        self.assertEqual(after[:2], ['mapping_pause', 'disarm'], names)
        self.assertFalse(self.agent.gate['armed'])
        self.assertEqual(self.agent.gate['mapping'], 'PAUSED')
        self.assertIsNone(self.f.lease_view('R'))
        self.assertTrue(self.f.db.q("SELECT 1 FROM events WHERE kind='distributed_op' AND message='admin: disarm'"))

    def signal_case(self, sig):
        p = self.mapping_running()
        os.kill(p.pid, sig)
        self.finished(p, cli.EXIT_TRIPPED)
        self.assert_stopped()
        text = '\n'.join(p.lines)
        self.assertIn('SIGNAL:' + sig.name, text)
        self.assertEqual(p.lines[-1], 'CLI_RESULT session STOPPED_BY_WATCH 3')

    def test_ssh_hangup(self):
        self.signal_case(signal.SIGHUP)

    def test_ctrl_c(self):
        self.signal_case(signal.SIGINT)

    def test_sigterm(self):
        self.signal_case(signal.SIGTERM)

    def test_ctrl_z_stops_instead_of_suspending(self):
        self.signal_case(signal.SIGTSTP)

    def test_two_signals_do_not_cut_the_stop_short(self):
        p = self.mapping_running()
        os.kill(p.pid, signal.SIGINT); time.sleep(0.3); os.kill(p.pid, signal.SIGINT); os.kill(p.pid, signal.SIGHUP)
        self.finished(p, cli.EXIT_TRIPPED)
        self.assert_stopped()

    def test_input_closed(self):
        p = self.mapping_running()
        p.stdin.close()
        self.finished(p, cli.EXIT_TRIPPED)
        self.assert_stopped()

    def test_terminal_output_gone(self):
        # 읽는 쪽이 사라진 터미널: 파이프의 읽기 끝을 닫으면 다음 출력이 EPIPE가 된다.
        r, w = os.pipe()
        p = subprocess.Popen(self.argv('session'), stdin=subprocess.PIPE, stdout=w, stderr=subprocess.STDOUT,
                             env=dict(os.environ, XDG_RUNTIME_DIR=self.tmp), start_new_session=True)
        os.close(w)
        self.procs.append(p)
        seen, end = b'', time.time() + 20
        while '감시 세션 시작'.encode() not in seen and time.time() < end:
            if select.select([r], [], [], 0.2)[0]:
                seen += os.read(r, 4096)
        for line in ('arm', 'y'):
            self.send(p, line)
        # 게이트 반영만이 아니라 서버가 armed 보고를 받은 뒤에 start를 보낸다(그 전의 start는 서버가 거부한다).
        armed = lambda: self.f.robot_view(self.f.robots['R'])['distributed']['goal_gate'].get('armed') is True
        self.assertTrue(self.wait_for(armed), self.agent.ops)
        for line in ('start', 'y'):
            self.send(p, line)
        self.assertTrue(self.wait_for(lambda: self.agent.gate['mapping'] == 'RUNNING'), self.agent.ops)
        os.close(r)
        self.send(p, 'status')
        self.assertEqual(p.wait(60), cli.EXIT_TRIPPED)
        self.assert_stopped()

    def test_quit(self):
        p = self.mapping_running()
        self.send(p, 'quit')
        self.finished(p, cli.EXIT_OK)
        self.assert_stopped()

    def test_lease_forced_away(self):
        from fleet_server.auth import Principal
        p = self.mapping_running()
        self.f.lease_action('R', Principal('admin', 'admin'), 'force_release')
        self.finished(p, cli.EXIT_TRIPPED)
        self.assertEqual((self.agent.gate['armed'], self.agent.gate['mapping']), (False, 'PAUSED'))
        self.assertIn('LEASE_LOST', '\n'.join(p.lines))

    def test_sigkill_is_not_covered(self):
        """한계 고정: 강제 종료는 막지 못한다. 서버 측 Lease 상실 정지(B1)가 없으면 맵핑이 계속 RUNNING이다."""
        p = self.mapping_running()
        p.kill(); p.wait(5)
        time.sleep(2.0)
        self.assertEqual(self.agent.gate['mapping'], 'RUNNING')
        self.assertNotIn('disarm', [op for op, _ in self.agent.ops])
        # 다음 세션은 남은 상태를 먼저 멈춘다.
        again = self.session()
        self.assertIn('감시 없이 남아 있는', '\n'.join(again.lines))
        self.assertEqual((self.agent.gate['armed'], self.agent.gate['mapping']), (False, 'PAUSED'))
        self.send(again, 'quit')
        self.finished(again, cli.EXIT_OK)

    def test_save_goal_cancel_and_stop_inside_session(self):
        p = self.session()
        self.send(p, 'save map_a')
        self.expect(p, 'save → ')
        self.send(p, 'arm'); self.send(p, 'y')
        self.expect(p, 'arm → SUCCEEDED')
        self.send(p, 'goal 1.0 0.5 90'); self.send(p, 'y')
        self.expect(p, '임무 m_')
        missions = self.f.missions('R')
        self.assertEqual(len(missions), 1, '\n'.join(p.lines))
        self.assertAlmostEqual(missions[0]['goal']['yaw_rad'], 1.5707963, places=5)
        self.send(p, 'cancel')
        self.expect(p, '취소 요청')
        self.assertTrue(self.f.mission(missions[0]['mission_id'])['cancel_requested']
                        or self.f.mission(missions[0]['mission_id'])['status'] == 'CANCELED')
        self.send(p, 'stop')
        self.expect(p, '정지 요청 → 게이트 정지 확인', 30)
        self.send(p, 'status'); self.send(p, 'events'); self.send(p, 'help'); self.send(p, 'nonsense')
        self.expect(p, '모르는 명령')
        self.send(p, 'quit')
        self.finished(p, cli.EXIT_OK)
        names = [op for op, _ in self.agent.ops]
        self.assertEqual(names[:2], ['save', 'arm'], names)
        self.assertNotIn('INTERNAL_ERROR', '\n'.join(p.lines))

    def test_recover_needs_confirmation_and_server_evidence(self):
        no = self.cli('recover', '--robot', '--note', 'checked robot is stopped', input='\n')
        self.assertEqual(no.returncode, cli.EXIT_REFUSED, no.stdout)
        self.assertIn('취소', no.stdout)
        refused = self.cli('recover', '--robot', '--note', 'checked robot is stopped', '--yes')
        self.assertEqual(refused.returncode, cli.EXIT_REFUSED, refused.stdout)
        self.assertIn('not_recoverable', refused.stdout)

    def test_killed_client_is_stopped_by_server_after_lease_loss(self):
        """B1: CLI가 SIGKILL로 죽어 정지 요청을 못 보내도, Lease 만료를 본 서버가 승인 해제·맵핑 정지를 보낸다."""
        if not hasattr(self.f, 'check_drive_authority'):
            self.skipTest('서버에 B1(운영 권한 상실 정지)이 없다')
        p = self.mapping_running()
        p.kill(); p.wait(5)
        self.f.db.x('UPDATE locks SET expires_at=? WHERE robot_id=?', (time.time() - 1, 'R'))   # TTL 경과를 앞당긴다
        started = time.monotonic()
        self.assertTrue(self.wait_for(lambda: not self.agent.gate['armed'] and self.agent.gate['mapping'] == 'PAUSED', 10), self.agent.ops)
        self.assertTrue(self.wait_for(lambda: self.f.drive_revocation('R') is None, 10))
        self.assertLess(time.monotonic() - started, 6.0)
        self.assertFalse([op for op, _ in self.agent.ops[2:] if op in ('arm', 'mapping_start', 'mapping_resume')])

    def test_new_session_does_not_inherit_a_live_lease(self):
        from fleet_server.auth import Principal
        first = self.f.lease_action('R', Principal('admin', 'admin'), 'acquire', 60)
        p = self.session()
        self.assertNotEqual(self.f.lease_view('R')['epoch'], first['epoch'])
        self.send(p, 'quit')
        self.finished(p, cli.EXIT_OK)

    def test_second_session_is_refused(self):
        p = self.session()
        second = self.cli('session', env=dict(os.environ, XDG_RUNTIME_DIR=self.tmp), input='')
        self.assertEqual(second.returncode, cli.EXIT_USAGE, second.stdout)
        self.assertIsNone(p.poll())

    def test_one_shot_commands_and_records(self):
        self.agent.gate.update(armed=True, arm_id='arm-0', mapping='RUNNING')
        time.sleep(0.5)
        status = self.cli('status', '--json')
        self.assertEqual(status.returncode, 0, status.stdout)
        body = json.loads(status.stdout.splitlines()[0])
        self.assertEqual((body['quiet'], body['report_fresh']), (False, True))
        halted = self.cli('halt')
        self.assertEqual(halted.returncode, 0, halted.stdout)
        self.assertEqual((self.agent.gate['armed'], self.agent.gate['mapping']), (False, 'PAUSED'))
        stopped = self.cli('stop')
        self.assertEqual(stopped.returncode, 0, stopped.stdout)
        self.assertEqual(self.agent.gate['mapping'], 'STOPPED')
        for name in ('events', 'lease', 'release'):
            self.assertEqual(self.cli(name).returncode, 0, name)
        logs = ''.join(p.read_text() for p in Path(self.tmp, 'clilog').iterdir())
        for name in ('admin', 'operator', 'viewer', 'agent-R'):
            token = Path(self.tmp, 'secrets', name + '.token').read_text().strip()
            self.assertNotIn(token, logs + status.stdout + halted.stdout + stopped.stdout)
        self.assertEqual({os.stat(p).st_mode & 0o777 for p in Path(self.tmp, 'clilog').iterdir()}, {0o600})

    def test_viewer_reads_but_cannot_stop_and_bad_token_stops_at_once(self):
        self.assertEqual(self.cli('status', token='viewer').returncode, 0)
        self.assertEqual(self.cli('disarm', token='viewer').returncode, cli.EXIT_REFUSED)
        self.assertEqual(self.cli('session', token='viewer', input='').returncode, cli.EXIT_USAGE)
        bad = Path(self.tmp, 'secrets', 'bad.token'); bad.write_text('wrong\n'); bad.chmod(0o600)
        p = self.cli('halt', token='bad')
        self.assertEqual(p.returncode, cli.EXIT_UNCONFIRMED, p.stdout)
        self.assertEqual(p.stdout.count('401'), 1, p.stdout)
        self.assertEqual(self.cli('status').returncode, 0)          # 계정 전체가 잠기지 않았다
        self.assertEqual(self.agent.ops, [])

    def test_proxy_environment_is_ignored(self):
        env = dict(os.environ, http_proxy='http://127.0.0.1:9', HTTP_PROXY='http://127.0.0.1:9', no_proxy='')
        self.assertEqual(self.cli('status', env=env).returncode, 0)


if __name__ == '__main__':
    unittest.main()
