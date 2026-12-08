#!/usr/bin/env python3
"""d43 통합 후보(d35 웹 사본 + 엄격한 정지 규칙 + 감독 후보)의 격리 시험. ROS·LIMO·모터 없음, 서비스와 Agent 는 가짜 프로세스다.
01~15 는 후보 1·2 의 시험을 새 후보에 다시 돌린 것(11 은 새 규칙에 맞게 바꿈), 14b~14g 와 30 이 새 항목이다.
15 는 조정 필요 임무를 남겨 그 뒤의 평소 정지가 거부되므로, 새 항목은 15 앞에 두고 30 은 그 상태 자체를 시험한다.
D43_APP, D43_CAND 는 run_integ.sh 가 정한다."""
import json, os, signal, sqlite3, subprocess, sys, tempfile, time, unittest
from pathlib import Path

D43 = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(D43 / 'tests'))
import test_runtime as t1
import test_runtime2 as t2
from limo_robot_agent import supervisor as sm

boot = t2.boot


def external_agent():
    """감독 밖에서 띄운 'Agent' 흉내(명령줄에 agent_node 가 있는 프로세스)."""
    return subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(120)', 'agent_node'], start_new_session=True)


class Integ(t2.Runtime2):
    @classmethod
    def start_sup(cls):
        if not getattr(cls, '_cfg_done', False):
            for s in cls.cfg['services']:
                if s.get('group') == 'stack': s['safe_stop'] = True
            cls.cfg['services'].append(dict(name='stack-nosafe', cmd='exec sleep 600', group='stack', autostart=False,
                                            ready={'after_s': 0.5}, actions=['start', 'stop', 'retry', 'restart']))
            (cls.tmp / 'sup.json').write_text(json.dumps(cls.cfg)); cls._cfg_done = True
        super().start_sup()

    def events(self, kind):
        with sqlite3.connect(self.data / 'data' / 'fleet.db') as c:
            return c.execute('SELECT COUNT(*) FROM events WHERE kind=?', (kind,)).fetchone()[0]

    def dead_agent(self, stack='stack-nav-locked'):
        """스택 + 감독 Agent 를 켜고 Agent 보고를 끊은 뒤 Agent 프로세스를 죽인다. 부재 관찰이 쌓이기 전의 상태로 돌려준다."""
        self.agent_on.set(); time.sleep(1)
        self.do(stack, 'start'); self.state(stack, 'READY')
        if stack == 'stack-nav-locked':
            self.do('agent-nav', 'start'); self.state('agent-nav', 'READY')
            self.agent_on.clear(); time.sleep(3.5)
            os.kill(self.pid('agent-nav'), signal.SIGKILL); self.state('agent-nav', 'FAILED', 8)
        else:
            self.agent_on.clear(); time.sleep(3.5)

    def stop_when_allowed(self, service, t=15):
        got = {}
        def go():
            code, a = self.act(service, 'stop'); got.update(code=code, a=a); return code == 202
        self.assertTrue(t1.wait(go, t), got)
        return got['a']

    def cleanup(self, service):
        self.agent_on.set(); time.sleep(1.5)
        if self.svc(service).get('state') != 'STOPPED': self.idle_stop(service)

    def test_11_agent_process_dead_allows_stop_only(self):
        self.agent_on.set(); time.sleep(1)
        self.do('stack-nav-locked', 'start'); self.state('stack-nav-locked', 'READY')
        self.do('agent-nav', 'start'); self.state('agent-nav', 'READY')
        stack = self.pid('stack-nav-locked')
        self.agent_on.clear(); time.sleep(8)                                   # 보고는 끊겼지만 Agent 프로세스는 살아 있다
        code, r = self.act('stack-nav-locked', 'stop'); self.assertEqual(code, 409, r)
        self.assertIn('no process evidence', json.dumps(r))
        os.kill(self.pid('agent-nav'), signal.SIGKILL); self.state('agent-nav', 'FAILED')
        code, r = self.act('stack-nav-locked', 'stop'); self.assertEqual(code, 409, r)    # 방금 죽은 것은 아직 부재 확정이 아니다
        self.assertIn('not yet observed', json.dumps(r))
        for action in ('restart',):
            self.assertEqual(self.act('stack-nav-locked', action)[0], 409)
        a = self.stop_when_allowed('stack-nav-locked'); res = self.result(a['action_id'])
        self.assertEqual(res['status'], 'DONE', res)
        self.assertEqual(res['stages'], {'request': 'accepted', 'process_exit': 'confirmed', 'motor_stop': 'not_measured', 'mission_cancel': 'not_confirmed'})
        self.state('stack-nav-locked', 'STOPPED'); self.assertFalse(Path(f'/proc/{stack}').exists())
        self.assertGreaterEqual(self.events('service_stop_without_agent'), 1)
        self.assertEqual(self.act('stack-nav-locked', 'restart')[0], 409)
        self.cleanup('stack-nav-locked')

    def test_14b_not_safe_stop_service_is_refused(self):
        self.dead_agent('stack-nosafe'); time.sleep(2)
        code, r = self.act('stack-nosafe', 'stop'); self.assertEqual(code, 409, r); self.assertIn('safe_stop', json.dumps(r))
        self.cleanup('stack-nosafe')

    def test_14c_roles_and_lease_unchanged_without_agent(self):
        self.dead_agent(); time.sleep(4)
        ep = self.epoch(); body = {'service': 'stack-nav-locked', 'action': 'stop', 'epoch': ep}
        for who in ('viewer', 'operator', 'agent-limo'):
            self.assertIn(t1.req('/api/v1/robots/limo/services', self.tok[who], body)[0], (401, 403), who)
        self.assertEqual(t1.req('/api/v1/robots/limo/services', self.tok['admin'], dict(body, epoch=ep + 7))[0], 409)
        self.assertEqual(self.svc('stack-nav-locked')['state'], 'READY')
        self.result(self.stop_when_allowed('stack-nav-locked')['action_id']); self.cleanup('stack-nav-locked')

    def test_14d_external_agent_process_blocks_exception(self):
        self.dead_agent(); p = external_agent()
        try:
            time.sleep(5)
            code, r = self.act('stack-nav-locked', 'stop'); self.assertEqual(code, 409, r); self.assertIn('no process evidence', json.dumps(r))
        finally:
            p.kill(); p.wait()
        self.result(self.stop_when_allowed('stack-nav-locked')['action_id']); self.cleanup('stack-nav-locked')

    def test_14e_stale_supervisor_report_is_not_absence(self):
        self.dead_agent(); time.sleep(4)
        self.sup.send_signal(signal.SIGSTOP)
        try:
            time.sleep(3.6)
            code, r = self.act('stack-nav-locked', 'stop'); self.assertEqual(code, 409, r)
            self.assertTrue('too old' in json.dumps(r) or 'supervisor_unavailable' in json.dumps(r), r)
        finally:
            self.sup.send_signal(signal.SIGCONT)
        self.result(self.stop_when_allowed('stack-nav-locked')['action_id']); self.cleanup('stack-nav-locked')

    def test_14f_undelivered_stop_expires(self):
        self.dead_agent(); time.sleep(4)
        code, a = None, None
        def fresh():
            sa = (self.view().get('supervisor') or {}).get('age_s'); return sa is not None and sa <= 0.5
        self.assertTrue(t1.wait(fresh)); ep = self.epoch()
        self.sup.send_signal(signal.SIGSTOP)
        try:
            code, a = self.act('stack-nav-locked', 'stop', epoch=ep); self.assertEqual(code, 202, a)
            time.sleep(11)
        finally:
            self.sup.send_signal(signal.SIGCONT)
        r = self.result(a['action_id']); self.assertEqual(r['status'], 'EXPIRED', r)
        self.state('stack-nav-locked', 'READY')
        self.result(self.stop_when_allowed('stack-nav-locked')['action_id']); self.cleanup('stack-nav-locked')

    def test_14g_reports_without_scan_or_sequence_never_prove_absence(self):
        self.dead_agent(); time.sleep(1)
        self.sup.send_signal(signal.SIGSTOP)
        try:
            svcs = [dict(name='stack-nav-locked', state='READY', pid=999, safe_stop=True, actions=['stop']), dict(name='agent-nav', state='STOPPED', pid=None)]
            for extra in ({}, {'agent_scan': {'ok': True, 'present': 0}, 'seq': 5}, {'agent_scan': {'ok': False, 'present': 0}, 'seq': None},
                          {'agent_scan': {'ok': True, 'present': False}, 'seq': 6}):
                for _ in range(8):
                    body = dict({'robot_id': 'limo', 'boot_id': 'forged-boot', 'services': svcs}, **extra)
                    self.assertEqual(t1.req('/api/v1/agent/supervisor', self.tok['agent-limo'], body)[0], 200)
                    time.sleep(0.5)
                code, r = self.act('stack-nav-locked', 'stop'); self.assertEqual(code, 409, (extra, r))
        finally:
            self.sup.send_signal(signal.SIGCONT)
        time.sleep(2)
        self.result(self.stop_when_allowed('stack-nav-locked')['action_id']); self.cleanup('stack-nav-locked')

    def test_30_stop_without_agent_keeps_reconciliation_records(self):
        def mission():
            with sqlite3.connect(self.data / 'data' / 'fleet.db') as c:
                return c.execute("SELECT status FROM missions WHERE mission_id='m_run'").fetchone()[0]
        self.assertEqual(mission(), 'RECONCILIATION_REQUIRED')
        self.agent_on.set(); time.sleep(1.5)
        self.assertEqual(self.act('stack-nav-locked', 'start')[0] , 202); self.state('stack-nav-locked', 'READY')
        code, r = self.act('stack-nav-locked', 'stop'); self.assertEqual(code, 409, r)      # Agent 가 살아 있으면 기존 규칙 그대로
        self.agent_on.clear(); time.sleep(5)
        a = self.stop_when_allowed('stack-nav-locked'); res = self.result(a['action_id'])
        self.assertEqual(res['status'], 'DONE', res); self.assertEqual(mission(), 'RECONCILIATION_REQUIRED')


class Lifecycle(unittest.TestCase):
    """감독 객체를 직접 돌리는 실패 주입(서버 없음). 하위 프로세스는 이 namespace 안의 진짜 프로세스다."""
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix='d43life_')); (self.tmp / 'tok').write_text('t\n'); self.sups = []; self.extra = []

    def tearDown(self):
        for s in self.sups:
            for x in s.services: x.stop(1.0)
        for p in self.extra:
            if p.poll() is None: p.kill()
            p.wait()
        ok, procs = sm.scan_processes()
        for q in procs:
            if 'sleep 30' in q['cmd']:
                try: os.kill(q['pid'], signal.SIGKILL)
                except OSError: pass

    def make(self, cmd, **k):
        arm = self.tmp / 'arm'
        cfg = dict(robot_id='x', server_url='http://127.0.0.1:1', token_file=str(self.tmp / 'tok'), services=[
            dict(dict(name='stack-a', cmd=cmd, group='stack', autostart=False, safe_stop=True, stop_grace_s=1.0), **k),
            dict(name='stack-b', cmd='exec sleep 300', group='stack', autostart=False, safe_stop=True),
            dict(name='drive', cmd='exec sleep 300', group='stack', autostart=False, requires_arm=str(arm))])
        s = sm.Supervisor(cfg, str(self.tmp)); self.sups.append(s); return s

    def run_for(self, s, t):
        end = time.monotonic() + t
        while time.monotonic() < end: s.step(); time.sleep(0.1)

    def do(self, s, name, action, **k):
        r = s.apply(dict(service=name, action=action, **k)); self.run_for(s, 0.6); return r

    def find(self, text):
        return [p for p in sm.scan_processes()[1] if text in p['cmd'] and not p['cmd'].startswith('bash')]

    def kill_main(self, s):
        os.kill(s.by_name['stack-a'].proc.pid, signal.SIGKILL); self.run_for(s, 2.0)

    def test_new_session_child_survives_parent_and_is_caught(self):
        s = self.make('setsid sleep 301 & exec sleep 300'); (self.tmp / 'arm').write_text(boot)
        self.assertTrue(s.by_name['drive'].armed())
        self.do(s, 'stack-a', 'start'); self.kill_main(s)
        a = s.by_name['stack-a']; self.assertEqual(a.residual, 'failed'); self.assertIn('orphan', a.detail); self.assertEqual(len(self.find('sleep 301')), 1)
        ok, why, _ = self.do(s, 'stack-b', 'start'); self.assertFalse(ok); self.assertIn('orphan', why)
        self.assertFalse(s.by_name['drive'].armed())                              # 이전 구동 확인은 무효
        ok, why, st = self.do(s, 'stack-a', 'stop'); self.assertTrue(ok, why); self.assertEqual(st['process_exit'], 'confirmed')
        self.assertEqual(self.find('sleep 301'), []); self.assertTrue(self.do(s, 'stack-b', 'start')[0])

    def test_normal_stop_also_ends_new_session_child(self):
        s = self.make('setsid sleep 302 & exec sleep 300'); self.do(s, 'stack-a', 'start')
        ok, why, st = self.do(s, 'stack-a', 'stop'); self.assertTrue(ok, why); self.assertEqual(self.find('sleep 302'), [])

    def test_child_ignoring_int_and_term_is_killed(self):
        s = self.make(f"setsid {sys.executable} -c 'import signal,time; signal.signal(2,1); signal.signal(15,1); time.sleep(303)' & exec sleep 300")
        self.do(s, 'stack-a', 'start'); time.sleep(0.5)
        ok, why, st = self.do(s, 'stack-a', 'stop'); self.assertTrue(ok, why); self.assertEqual(self.find('time.sleep(303)'), [])

    def test_unkillable_process_blocks_new_starts(self):
        s = self.make('exec sleep 300'); (self.tmp / 'arm').write_text(boot); self.do(s, 'stack-a', 'start')
        real = os.kill, os.killpg
        os.kill = os.killpg = lambda *a: None
        try:
            ok, why, st = s.apply(dict(service='stack-a', action='stop'))
        finally:
            os.kill, os.killpg = real
        self.assertFalse(ok); self.assertEqual(st['process_exit'], 'failed')
        self.assertFalse(self.do(s, 'stack-b', 'start')[0]); self.assertFalse(s.by_name['drive'].armed())
        self.assertTrue(self.do(s, 'stack-a', 'stop')[0]); self.assertTrue(self.do(s, 'stack-b', 'start')[0])

    def test_scan_failure_is_unknown_not_gone(self):
        s = self.make('exec sleep 300'); self.do(s, 'stack-a', 'start'); real = sm.scan_processes
        sm.scan_processes = lambda: (False, [])
        try:
            ok, why, st = s.apply(dict(service='stack-a', action='stop'))
            self.assertFalse(ok); self.assertEqual(st['process_exit'], 'unknown')
            ok2, why2, _ = s.apply(dict(service='stack-b', action='start')); self.assertFalse(ok2)
            self.assertEqual(s.agent_scan()['ok'], False)
        finally:
            sm.scan_processes = real
        self.assertTrue(self.do(s, 'stack-a', 'stop')[0])

    def test_known_gap_env_cleared_child_is_missed_unless_conflict_pattern(self):
        s = self.make('setsid env -i /bin/sleep 304 & exec sleep 300', conflicts=[r'sleep 304']); self.do(s, 'stack-a', 'start')
        ok, why, st = self.do(s, 'stack-a', 'stop'); self.assertTrue(ok, why)      # 알려진 한계: 환경을 지운 자식은 '확인'으로 지나간다
        self.assertEqual(len(self.find('sleep 304')), 1)
        ok, why, _ = self.do(s, 'stack-a', 'start'); self.assertFalse(ok); self.assertIn('conflicting', why)   # 충돌 패턴이 있으면 중복 기동은 막는다
        for p in self.find('sleep 304'): os.kill(p['pid'], signal.SIGKILL)

    def test_external_duplicate_stack_and_held_device_refused(self):
        dev = self.tmp / 'ydlidar'; dev.write_text('')
        s = self.make('exec sleep 300', conflicts=[r'fake_controller_server'], exclusive_devices=[str(dev)])
        p = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)', 'fake_controller_server']); self.extra.append(p); time.sleep(0.3)
        ok, why, _ = self.do(s, 'stack-a', 'start'); self.assertFalse(ok); self.assertIn('conflicting', why)
        p.kill(); p.wait()
        q = subprocess.Popen([sys.executable, '-c', f'import time; f=open({str(dev)!r}); time.sleep(60)']); self.extra.append(q); time.sleep(0.8)
        ok, why, _ = self.do(s, 'stack-a', 'start'); self.assertFalse(ok); self.assertIn('device', why)
        q.kill(); q.wait()
        self.assertTrue(self.do(s, 'stack-a', 'start')[0])

    def test_new_supervisor_finds_new_session_orphan(self):
        s = self.make('setsid sleep 305 & exec sleep 300'); self.do(s, 'stack-a', 'start')
        os.kill(s.by_name['stack-a'].proc.pid, signal.SIGKILL); s.by_name['stack-a'].proc.wait()   # 감독도 함께 죽었다고 본다(step 안 함)
        s.lock_file.close(); self.sups.remove(s)
        n = self.make('setsid sleep 305 & exec sleep 300')
        self.assertEqual(n.by_name['stack-a'].residual, 'failed'); self.assertFalse(self.do(n, 'stack-b', 'start')[0])
        self.assertTrue(self.do(n, 'stack-a', 'stop')[0]); self.assertEqual(self.find('sleep 305'), [])

    def test_execution_time_recheck_refuses_when_agent_returned(self):
        s = self.make('exec sleep 300'); self.do(s, 'stack-a', 'start')
        p = external_agent(); self.extra.append(p); time.sleep(0.3)
        self.assertEqual(s.agent_scan()['present'], 1)
        ok, why, _ = s.apply(dict(service='stack-a', action='stop', require_agent_absent=True)); self.assertFalse(ok); self.assertIn('Agent process', why)
        self.assertIsNotNone(s.by_name['stack-a'].proc)
        p.kill(); p.wait()
        for action in ('start', 'restart'):
            self.assertFalse(s.apply(dict(service='stack-b', action=action, require_agent_absent=True))[0])
        self.assertTrue(s.apply(dict(service='stack-a', action='stop', require_agent_absent=True))[0])

    def test_residual_that_exits_by_itself_does_not_auto_restart(self):
        s = self.make('setsid sleep 2.5 & exec sleep 300'); self.do(s, 'stack-a', 'start')
        os.kill(s.by_name['stack-a'].proc.pid, signal.SIGKILL); self.run_for(s, 1.4)
        self.assertEqual(s.by_name['stack-a'].residual, 'failed'); self.run_for(s, 3.0)
        a = s.by_name['stack-a']; self.assertIsNone(a.residual); self.assertEqual(a.state, 'FAILED'); self.assertIsNone(a.proc)


LatchUnit = t2.LatchUnit

if __name__ == '__main__':
    unittest.main()
