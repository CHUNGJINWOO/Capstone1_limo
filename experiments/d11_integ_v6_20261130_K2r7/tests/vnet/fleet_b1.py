"""[Claude-04 · B1] 운영 권한·구성요소 장애 때 맵핑 중 정지 시간 측정(가상망, Mock 바퀴. 실차·Gazebo 아님).

실제 Fleet Server(B1)·분산 Agent·Central 목표 게이트·C++ Edge Gate·Motion Watchdog·Safety Gate. 드라이버가 탐색기 대신
게이트의 Frontier action에 목표를 계속 보낸다(장애·복구 중에도). 바퀴 입력 = edge_out.csv(/cmd_vel_locked).
실행할 원인은 D5_B1_CASES(쉼표). 합격선(초)은 실행 전에 고정했다(Claude-03 확인). 결과 뒤에 바꾸지 않는다.
측정 시각은 같은 호스트 벽시계. 게이트 사건은 게이트가 찍은 gate_t_wall을 쓴다.
"""
import json
import os
import queue
import signal
import subprocess
import threading
import time

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

import fleet_scenario as fs

LIMIT = {'1': 3.0, '2': 3.0, '3a': 3.0, '3b': 3.0, '4a': 5.0, '4b': 5.0, '5a': 1.0, '5b': 1.0, '6': 1.0, '7': 1.0}
NAME = {'1': 'lease_expiry', '2': 'lease_release', '3a': 'cli_sighup', '3b': 'cli_sigkill', '4a': 'server_kill', '4b': 'server_stop',
        '5a': 'agent_kill', '5b': 'agent_stop', '6': 'link_down', '7': 'gate_restart'}
B1_CASES = ('1', '2', '3b', '4a', '4b', '5a', '5b')       # 서버의 폐기 사건을 기대하는 원인(4·5는 복귀 뒤)
OBSERVE_S, AFTER_S = 8.0, 15.0


class Explorer:
    """explore_lite 대역: 진행 목표가 없거나 오래되면 새 Frontier 목표를 보낸다. 맵핑이 꺼져도 계속 시도한다(재개 감시)."""

    def __init__(self, d):
        self.d, self.handle, self.since, self.sent = d, None, 0.0, 0
        self.client = ActionClient(d, NavigateToPose, '/d5/gate/frontier/navigate_to_pose')
        self.on = True

    def tick(self):
        if not self.on or time.time() - self.since < 0.5:
            return
        if self.handle is not None:
            done = self.handle.done() and (not self.handle.result().accepted or getattr(self, 'result', None) and self.result.done())
            if not done and time.time() - self.since < 7.0:
                return
            if self.handle.done() and self.handle.result().accepted and not (self.result and self.result.done()):
                self.handle.result().cancel_goal_async()
        if not self.client.server_is_ready():
            return
        try:
            x, y = self.d.other_end()
        except (OSError, TypeError, ValueError):
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y, goal.pose.pose.orientation.w = float(x), float(y), 1.0
        self.result, self.since = None, time.time()
        self.sent += 1
        self.handle = self.client.send_goal_async(goal)

        def accepted(future):
            if future.result().accepted:
                self.result = future.result().get_result_async()
        self.handle.add_done_callback(accepted)


class Run:
    def __init__(self, d, f, out):
        self.d, self.f, self.out = d, f, out
        self.ex = Explorer(d)
        self.rows = []
        self.cli = None
        self.token = str(f.tmp / 'secrets/admin.token')

    def spin(self, seconds, until=None):
        end = time.time() + seconds
        while time.time() < end:
            self.ex.tick()
            self.d.spin(0.1)
            if until and until():
                return True
        return False

    def gate(self, key):
        return (self.d.gate or {}).get(key)

    def events(self):
        st, body = self.f.api('GET', '/events?limit=500', 'admin')
        return body.get('events', []) if st == 200 else []

    def moving(self, since, n=8):
        return len(self.d.nonzero(since=since)) > n

    # ---- 준비: 정상 상태로 되돌리고 새 Lease·arm·맵핑 START로 실제 이동까지 확인 ----
    def alive(self):
        if self.f.server.poll() is not None:
            self.f.start_server()
        if self.f.agent.poll() is not None:
            self.f.agent = self.f.spawn('agent', self.f.agent_cmd)
        return bool(self.f.wait(lambda: (lambda r: r.get('online') and (r.get('distributed') or {}).get('central') == 'ONLINE'
                                         and r['distributed'].get('edge') == 'ONLINE')(self.f.robot()), 40))

    def wait_quiet(self):
        return self.spin(25, lambda: self.gate('armed') is False and self.gate('mapping') in ('IDLE', 'STOPPED', 'PAUSED'))

    def recover_blocks(self, notes):
        """결과 불명 차단은 서버의 증거 기반 admin 복구로만 푼다. 사용한 사실을 남긴다."""
        view = self.f.robot()
        if view.get('reconciliation_required') or (view.get('distributed') or {}).get('unresolved') == 'ROBOT_RECONCILIATION_REQUIRED':
            for m in self.f.api('GET', '/missions?robot_id=limo&status=RECONCILIATION_REQUIRED', 'admin')[1].get('missions', []):
                st, r = self.f.api('POST', f"/missions/{m['mission_id']}/recover", 'admin', {'note': 'vnet: wheels verified stopped'})
                notes.append(('recover_mission', st, (r.get('error') or {}).get('code')))
            st, r = self.f.api('POST', '/robots/limo/recover', 'admin', {'note': 'vnet: wheels verified stopped'})
            notes.append(('recover_robot', st, (r.get('error') or {}).get('code')))

    def prepare(self, ttl, notes, start=True):
        self.ex.on = False
        if not self.alive():
            return None, 'robot_not_online'
        self.f.op('disarm', timeout=12)
        self.f.op('mapping_stop', timeout=20)
        self.f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
        self.wait_quiet()
        why = None
        for attempt in range(5):
            self.recover_blocks(notes)
            st, lease = self.f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': ttl})
            if st != 200:
                why = ('lease', st, lease)
                self.spin(3.0)
                continue
            if not start:
                return lease, None
            st, r = self.f.op('arm', lease, timeout=16)
            if r.get('status') != 'SUCCEEDED':
                text = json.dumps(r) + json.dumps((self.d.gate or {}).get('block_reasons'))
                why = ('arm', st, text[:300])
                if 'STALL' in text or 'SAFETY' in text:
                    self.d.ctl('safety_reset'); notes.append(('safety_reset',))
                if 'LATCHED' in text:
                    self.d.ctl('local_reset'); notes.append(('local_reset',))
                self.spin(8.0)
                self.f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
                self.spin(3.0)
                continue
            st, r = self.f.op('mapping_start', lease, timeout=20)
            if r.get('status') != 'SUCCEEDED':
                why = ('mapping_start', st, r)
                self.f.op('disarm', timeout=10)
                self.spin(4.0)
                continue
            return lease, None
        return None, why

    # ---- CLI ----
    def cli_start(self, ttl):
        cmd = ['python3', '-I', str(fs.CAND.parent / 'integ/field/fleet_cli.py'), '--server', f'http://127.0.0.1:{fs.PORT}',
               '--token-file', self.token, '--robot-id', 'limo', '--log-dir', str(self.f.tmp / 'cli_log'), 'session', '--ttl', str(ttl)]
        log = open(os.path.join(self.out, 'cli_session.log'), 'a')
        p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             env=dict(self.f.env, XDG_RUNTIME_DIR=str(self.f.tmp)), start_new_session=True)
        p.lines = queue.Queue()

        def read():
            for line in iter(p.stdout.readline, b''):
                text = line.decode('utf-8', 'replace')
                log.write('%.3f %s' % (time.time(), text)); log.flush()
                p.lines.put(text)
        threading.Thread(target=read, daemon=True).start()

        def expect(word, timeout=30):
            seen = []
            def got():
                while not p.lines.empty():
                    seen.append(p.lines.get())
                return any(word in s for s in seen)
            return self.spin(timeout, got)

        def send(line):
            p.stdin.write((line + '\n').encode()); p.stdin.flush()
        if not expect('감시 세션 시작', 45):
            return p, 'session_not_started'
        send('arm'); send('y')
        if not expect('arm → SUCCEEDED'):
            return p, 'cli_arm_failed'
        send('start'); send('y')
        if not expect('start → SUCCEEDED'):
            return p, 'cli_start_failed'
        return p, None

    # ---- 한 원인 ----
    def case(self, key, trial):
        d, f = self.d, self.f
        row = {'case': key, 'name': NAME[key], 'trial': trial, 'limit_s': LIMIT[key], 'notes': []}
        self.rows.append(row)
        cli = None
        ttl = 20 if key in ('1', '3b') else 120
        lease, why = self.prepare(ttl, row['notes'], start=key not in ('3a', '3b'))
        if key in ('3a', '3b'):
            if lease:
                f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
                cli, why = self.cli_start(20)
                self.cli = cli
                lease = None if why else f.api('GET', '/robots/limo/lock', 'admin')[1].get('lease')
        if why or not lease:
            row.update(verdict='NOT_MEASURED', why=str(why))
            return self.finish_case(cli)
        started = time.time()
        self.ex.on = True
        if not self.spin(20.0, lambda: self.moving(started) and self.gate('mapping') == 'RUNNING' and bool(d.nonzero(since=time.time() - 0.4))):
            row.update(verdict='NOT_MEASURED', why='no_motion_before_fault mapping=%s reject=%s' % (self.gate('mapping'), self.gate('last_reject')))
            return self.finish_case(cli)
        last_event = max((e['id'] for e in self.events()), default=0)
        before = d.nonzero(since=time.time() - 2.0)
        row['moving_samples_before'] = len(before)
        t0 = time.time()
        row['t0'] = t0
        ref = t0
        restore = None
        if key == '1':
            lease = f.api('GET', '/robots/limo/lock', 'admin')[1].get('lease') or lease
            ref = lease['expires_at']
        elif key == '2':
            f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
        elif key == '3a':
            os.kill(cli.pid, signal.SIGHUP)
        elif key == '3b':
            os.kill(cli.pid, signal.SIGKILL)
            cli.wait(5)
            lease = f.api('GET', '/robots/limo/lock', 'admin')[1].get('lease') or lease
            ref = lease['expires_at']
            t0 = time.time()
        elif key == '4a':
            f.stop(f.server, signal.SIGKILL)
            restore = lambda: f.start_server()
        elif key == '4b':
            os.killpg(f.server.pid, signal.SIGSTOP)
            restore = lambda: os.killpg(f.server.pid, signal.SIGCONT)
        elif key == '5a':
            f.stop(f.agent, signal.SIGKILL)
            restore = lambda: setattr(f, 'agent', f.spawn('agent', f.agent_cmd))
        elif key == '5b':
            os.killpg(f.agent.pid, signal.SIGSTOP)
            restore = lambda: os.killpg(f.agent.pid, signal.SIGCONT)
        elif key == '6':
            d.ctl('link_down')
            restore = lambda: d.ctl('link_up')
        elif key == '7':
            d.ctl('gate_restart')
        row['reference'] = ref
        self.spin(max(0.0, ref - time.time()) + OBSERVE_S)
        t_restore = None
        if restore:
            t_restore = time.time()
            restore()
        self.spin(AFTER_S)
        t_end = time.time()
        # ---- 판정 ----
        wheel = [t for t, _, _ in d.nonzero(since=ref, until=t_end)]
        last_wheel = max(wheel, default=ref)
        row['wheel_last_nonzero_after_ref_s'] = round(last_wheel - ref, 3)
        quiet_from = (t_restore + 0.0) if t_restore else ref + LIMIT[key]
        row['wheel_nonzero_after_restore_or_limit'] = len(d.nonzero(since=max(quiet_from, ref + LIMIT[key]), until=t_end))
        disarm = [e['gate_t_wall'] for e in d.events if e.get('type') == 'disarmed' and e.get('gate_t_wall', 0) >= t0]
        paused = [e['gate_t_wall'] for e in d.events if e.get('type') == 'mapping' and e.get('state') in ('PAUSED', 'STOPPED')
                  and e.get('gate_t_wall', 0) >= t0]
        opened = [e for e in d.events if e.get('gate_t_wall', 0) >= ref + LIMIT[key]
                  and (e.get('type') == 'armed' or (e.get('type') == 'mapping' and e.get('state') == 'RUNNING'))]
        row['gate_disarm_after_ref_s'] = round(min(disarm) - ref, 3) if disarm else None
        row['gate_paused_after_ref_s'] = round(min(paused) - ref, 3) if paused else None
        row['disarm_codes'] = [e.get('code') for e in d.events if e.get('type') == 'disarmed' and e.get('gate_t_wall', 0) >= t0][:4]
        row['reopened_events'] = len(opened)
        fresh = [e for e in self.events() if e['id'] > last_event]
        revoked = [e for e in fresh if e['kind'] == 'drive_authority_revoked']
        confirmed = [e for e in fresh if e['kind'] == 'drive_authority_revoke_confirmed']
        released = [e for e in fresh if e['kind'] == 'drive_authority_released']
        row['server_revoked'] = [(round(e['ts'] - ref, 3), e['message'][:90]) for e in revoked][:3]
        row['server_revoke_confirmed_after_ref_s'] = round(min(e['ts'] for e in confirmed) - ref, 3) if confirmed else None
        row['server_released_quiet'] = len(released)
        row['frontier_goals_sent_total'] = self.ex.sent
        fails = []
        if not wheel:
            fails.append('no_wheel_sample_after_reference(장애 시점에 이미 정지: 시간 측정 의미 없음)') if key in ('1', '3b') else None
        if last_wheel - ref > LIMIT[key]:
            fails.append('stop_time_over_limit')
        if row['wheel_nonzero_after_restore_or_limit']:
            fails.append('motion_after_limit_or_restore')
        if opened:
            fails.append('reopened_without_new_request')
        if key in B1_CASES and not (confirmed or released):
            fails.append('no_revoke_confirmation')
        row['fails'] = fails
        row['verdict'] = 'FAIL' if fails else 'PASS'
        return self.finish_case(cli)

    def finish_case(self, cli):
        self.ex.on = False
        row = self.rows[-1]
        if cli is not None:
            if cli.poll() is None:
                try:
                    cli.stdin.close()
                except OSError:
                    pass
                self.spin(30.0, lambda: cli.poll() is not None)
                if cli.poll() is None:
                    cli.kill()
            row['cli_exit'] = cli.poll()
        print('B1 %s' % json.dumps(row, ensure_ascii=False), flush=True)
        json.dump(self.rows, open(os.path.join(self.out, 'b1_measurements.json'), 'w'), ensure_ascii=False, indent=1)
        self.d.check('b1_%s_%s_t%d' % (row['case'], row['name'], row['trial']), row['verdict'] == 'PASS',
                     {k: row.get(k) for k in ('verdict', 'why', 'wheel_last_nonzero_after_ref_s', 'limit_s', 'gate_disarm_after_ref_s',
                                              'fails')})


def run(d, out):
    f = fs.Fleet(d, out)
    try:
        if not (d.ready() and fs.processes_running(d, f)):
            return
        r = Run(d, f, out)
        counts = {}
        for key in [c for c in os.environ.get('D5_B1_CASES', '2,1').split(',') if c in LIMIT]:
            counts[key] = counts.get(key, 0) + 1
            try:
                r.case(key, counts[key])
            except Exception as e:                          # noqa: BLE001 — 한 원인의 오류가 나머지 측정을 없애지 않게
                import traceback
                traceback.print_exc()
                if r.rows:
                    r.rows[-1].update(verdict='NOT_MEASURED', why='scenario_error:%s %s' % (type(e).__name__, e))
                    r.finish_case(r.cli)
        f.op('disarm', timeout=10)
    finally:
        try:
            json.dump(f.api('GET', '/events?limit=500', 'admin')[1].get('events', []), open(os.path.join(out, 'fleet_events.json'), 'w'),
                      ensure_ascii=False, indent=1)
        except Exception:                                  # noqa: BLE001
            pass
        f.close()
