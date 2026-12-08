"""D5 Fleet 통합 시나리오(Local ns, loopback HTTP): 실제 Fleet Server(후보, --central-goal-gate) + 분산 Robot Agent + 목표 게이트
+ 실제 Edge Gate(가상망) + Mock 로봇. 권한 → Lease → arm → 임무 → 검증 → Edge 승인 → 이동 → 도착/취소/Lease 상실/서버 재시작.
시험 토큰은 저장소 밖 임시 폴더에 만들고 끝나면 지운다. 브라우저 화면 조작은 이 시험에 없다(API 수준)."""
import json
import math
import os
import signal
import subprocess
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path

PORT, VPORT = 18590, 18591                       # lo-only netns 안이라 호스트 포트와 겹치지 않는다
CAND = Path(__file__).resolve().parents[2] / 'candidate'


class Fleet:
    def __init__(self, d, out):
        self.d, self.out = d, out
        self.tmp = Path(tempfile.mkdtemp(prefix='d5fleet-'))
        with open(os.path.join(out, 'tmp_paths.tsv'), 'a') as record:       # 중단돼도 바깥 단계가 DB·저널을 찾는다
            record.write('fleet\t%s\n' % self.tmp)
        self.env = dict(os.environ, PYTHONPATH=':'.join([str(CAND / 'fleet_control/server'), str(CAND / 'fleet_control/agent/limo_robot_agent'),
                                                         os.environ.get('PYTHONPATH', '')]), PYTHONDONTWRITEBYTECODE='1')
        subprocess.run(['python3', '-s', '-m', 'fleet_server', 'init', '--data-dir', str(self.tmp / 'data'), '--secrets-dir',
                        str(self.tmp / 'secrets'), '--robots', 'limo'], env=self.env, check=True, capture_output=True)
        self.tok = {p.stem: p.read_text().strip() for p in (self.tmp / 'secrets').glob('*.token')}
        self.server = self.agent = None
        self.start_server()
        self.agent_cmd = ['python3', '-s', '-m', 'limo_robot_agent.distributed_adapter', '--simulated', '--server', f'http://127.0.0.1:{PORT}',
                          '--token-file', str(self.tmp / 'secrets/agent-limo.token'), '--robot-id', 'limo',
                          '--state-dir', str(self.tmp / 'agent_state')]
        self.agent = self.spawn('agent', self.agent_cmd)

    def spawn(self, name, cmd):
        log = open(os.path.join(self.out, f'fleet_{name}.log'), 'a')
        return subprocess.Popen(cmd, env=self.env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def start_server(self, gate=True):
        cmd = ['python3', '-s', '-m', 'fleet_server', 'serve', '--data-dir', str(self.tmp / 'data'), '--bind', '127.0.0.1',
               '--port', str(PORT), '--visitor-port', str(VPORT)] + (['--central-goal-gate'] if gate else [])
        self.server = self.spawn('server', cmd)
        end = time.time() + 15
        while time.time() < end:
            if self.api('GET', '/health', None)[0] == 200:
                return True
            time.sleep(0.2)
        return False

    def stop(self, p, sig=signal.SIGINT):
        if p is None or p.poll() is not None:
            return
        os.killpg(p.pid, sig)
        try:
            p.wait(6)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)

    def close(self):
        self.stop(self.agent)
        self.stop(self.server)
        # 지우지 않는다: 프로세스가 모두 끝난 뒤 실행기가 DB·저널을 보존하고 정리한다.

    def api(self, method, path, who, body=None, raw=False, port=PORT):
        req = urllib.request.Request(f'http://127.0.0.1:{port}/api/v1{path}', method=method,
                                     data=None if body is None else json.dumps(body).encode(), headers={'Content-Type': 'application/json'})
        if who:
            req.add_header('Authorization', 'Bearer ' + self.tok[who])
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                data = r.read()
                return r.status, data if raw else json.loads(data)
        except urllib.error.HTTPError as e:
            try:
                return e.code, json.loads(e.read())
            except ValueError:
                return e.code, {}
        except (urllib.error.URLError, OSError):
            return 0, {}

    def wait(self, pred, timeout=15):
        end = time.time() + timeout
        while time.time() < end:
            self.d.spin(0.25)
            v = pred()
            if v:
                return v
        return None

    def robot(self):
        return self.api('GET', '/robots/limo', 'admin')[1]

    def op(self, name, lease=None, timeout=30, **extra):
        st, r = self.api('POST', '/robots/limo/distributed-op', 'admin', {'op': name, 'lease_epoch': lease and lease['epoch'], **extra})
        if st != 202:
            return st, r
        cid = r['command_id']
        done = self.wait(lambda: (lambda c: c if c.get('status') in ('SUCCEEDED', 'FAILED', 'REJECTED', 'EXPIRED') else None)(
            self.api('GET', f'/robots/limo/distributed-op/{cid}', 'admin')[1]), timeout)
        return st, done or {'status': 'TIMEOUT'}

    def mission(self, x, y, lease, key, **over):
        dist = self.robot().get('distributed') or {}
        body = {'robot_id': 'limo', 'type': 'navigate_to_pose', 'goal': {'frame_id': 'map', 'x': x, 'y': y, 'yaw_rad': 0.0},
                'idempotency_key': key, 'lease_id': lease['lease_id'], 'lease_epoch': lease['epoch'],
                'map_id': dist.get('map_id'), 'map_version': dist.get('map_version')}
        body.update(over)
        return self.api('POST', '/missions', 'admin', body)

    def status(self, mid):
        return self.api('GET', f'/missions/{mid}', 'admin')[1]

    def terminal(self, mid, timeout=60):
        return self.wait(lambda: (lambda m: m if m.get('status') in ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED', 'EXPIRED', 'RECONCILIATION_REQUIRED') else None)(self.status(mid)), timeout) or self.status(mid)


def processes_running(d, f):
    ok = f.server.poll() is None and f.agent.poll() is None and f.api('GET', '/health', None)[0] == 200
    return d.check('fleet_server_and_agent_running', ok, {'server': f.server.poll(), 'agent': f.agent.poll()})


def local_reset_after_latch(d, f, lease, old_mid):
    """해제 전 arm 거부 → 해제 한 번 → 해제만으로 재개 없음. 이어지는 기존 단계가 새 arm·새 임무를 만든다."""
    t0 = time.time()
    _, r = f.op('arm', lease, timeout=14)
    d.spin(2.0)
    if not d.check('arm_rejected_while_edge_latched', r.get('status') != 'SUCCEEDED' and 'LATCHED_RESET_REQUIRED' in json.dumps(r)
                   and not (d.gate or {}).get('armed') and not d.nonzero(since=t0), r):
        return False
    def replies():
        try:
            return [json.loads(x) for x in open(os.path.join(f.out, 'local_reset.log')) if x.startswith('{')]
        except (OSError, ValueError):
            return []
    seen = len(replies())
    tr = time.time()
    d.ctl('local_reset')
    d.spin(10.0)
    rows = replies()[seen:]                      # 이번 요청의 응답만(앞 해제의 성공을 다시 세지 않는다)
    if not d.check('edge_operator_reset_accepted', bool(rows) and rows[-1].get('success') is True, rows[-1:]):
        return False
    status = f.status(old_mid).get('status')
    return d.check('no_resume_after_edge_reset_alone', not d.nonzero(since=tr) and not (d.gate or {}).get('armed')
                   and status in ('CANCELED', 'FAILED', 'REJECTED', 'EXPIRED', 'RECONCILIATION_REQUIRED'),
                   {'nonzero': len(d.nonzero(since=tr)), 'old_mission': status})


def run(d, out):
    f = Fleet(d, out)
    try:
        # mock 프로파일은 Watchdog 허가가 승인 증거라 Fleet·Agent를 먼저 띄운 뒤 실제 준비 상태를 확인한다(판정 항목은 그대로).
        if not (d.ready() and processes_running(d, f)):
            return
        view = f.wait(lambda: (lambda r: r if r.get('distributed', {}) and r['distributed'].get('central') == 'ONLINE'
                               and r['distributed'].get('edge') == 'ONLINE' else None)(f.robot()), 40)
        d.check('fleet_distributed_view_online', bool(view), view and view['distributed'].get('block_reasons'))
        dist = view['distributed']
        d.check('motion_not_allowed_before_arm', dist['motion_allowed'] is False and any('NOT_ARMED' in x for x in dist['block_reasons']),
                dist['block_reasons'])
        goal = {'robot_id': 'limo', 'type': 'navigate_to_pose', 'goal': {'frame_id': 'map', 'x': 0.6, 'y': 0.0}, 'idempotency_key': 'v1',
                'lease_id': 'lease_1', 'lease_epoch': 1, 'map_id': dist['map_id'], 'map_version': dist['map_version']}
        d.check('viewer_cannot_create_mission', f.api('POST', '/missions', 'viewer', goal)[0] == 403)
        d.check('operator_cannot_arm', f.api('POST', '/robots/limo/distributed-op', 'operator', {'op': 'arm', 'lease_epoch': 1})[0] == 403)
        d.check('rmf_cannot_arm', f.api('POST', '/robots/limo/distributed-op', 'rmf-limo', {'op': 'arm', 'lease_epoch': 1})[0] == 403)
        d.check('visitor_surface_has_no_management_api', f.api('GET', '/robots/limo', 'admin', port=VPORT)[0] == 404)
        st, r = f.op('arm')
        d.check('arm_without_lease_rejected', st == 409 and r.get('error', {}).get('code', r.get('code')) in ('lease_required', None), (st, r))
        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 120})
        lease = lease.get('lease', lease)
        d.check('lease_acquired', st == 200 and lease.get('epoch'), lease)
        st, r = f.mission(0.6, 0.0, lease, 'before-arm')
        d.check('mission_before_arm_rejected_with_reason', st == 409 and 'NOT_ARMED' in json.dumps(r), (st, r))
        t0 = time.time()
        st, r = f.op('arm', lease)
        d.check('arm_via_web_api_succeeded', st == 202 and r.get('status') == 'SUCCEEDED', (st, r))
        ready = f.wait(lambda: f.robot()['distributed'].get('motion_allowed') is True, 10)
        d.check('motion_allowed_shown_after_arm', bool(ready), f.robot()['distributed'].get('block_reasons'))
        d.check('arm_alone_causes_no_motion', not d.nonzero(since=t0), len(d.nonzero(since=t0)))
        st, r = f.mission(0.6, 0.0, lease, 'wrong-map', map_version='other')
        d.check('wrong_map_rejected', st == 409 and 'map_binding_mismatch' in json.dumps(r), (st, r))
        st, r = f.mission(0.6, 0.0, lease, 'stale-lease', lease_epoch=lease['epoch'] + 1, lease_id='lease_%d' % (lease['epoch'] + 1))
        d.check('wrong_lease_rejected', st == 409, (st, r))
        png = f.api('GET', '/robots/limo/map.png', 'admin', raw=True)
        d.check('map_preview_png', png[0] == 200 and bytes(png[1])[:4] == b'\x89PNG', (png[0], len(png[1]) if png[0] == 200 else png[1]))
        # 게이트가 거부하는 임무는 서버에서도 REJECTED로 끝난다(HTTP 접수 ≠ 목표 수락)
        st, m = f.mission(-0.8, -0.6, lease, 'unknown-goal')
        if st == 201:
            m = f.terminal(m['mission_id'], 20)
        d.check('gate_rejection_visible_on_mission', m.get('status') == 'REJECTED' and 'UNKNOWN' in m.get('detail', ''), (st, m.get('status'), m.get('detail')))
        # 정상 임무
        t0 = time.time()
        st, m = f.mission(0.65, 0.1, lease, 'ok-1')
        d.check('mission_created', st == 201, (st, m))
        mid = m.get('mission_id')
        seen = []
        end = time.time() + 60
        while time.time() < end:
            cur = f.status(mid).get('status')
            if not seen or seen[-1] != cur:
                seen.append(cur)
            if cur in ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED', 'RECONCILIATION_REQUIRED'):
                break
            d.spin(0.2)
        p = d.pose()
        d.check('mission_succeeded_end_to_end', seen[-1] == 'SUCCEEDED' and math.hypot(p[0] - 1.65, p[1] - 1.1) < 0.25 and d.nonzero(since=t0),
                (seen, p, f.status(mid).get('detail')))
        t1 = time.time()
        st, again = f.mission(0.65, 0.1, lease, 'ok-1')
        d.spin(3.0)
        d.check('idempotent_resubmit_not_reexecuted', st == 200 and again.get('mission_id') == mid and again.get('created') is False
                and not d.nonzero(since=t1), (st, again.get('mission_id'), len(d.nonzero(since=t1))))
        # 취소
        tx, ty = d.other_end()
        t0 = time.time()
        st, m = f.mission(tx, ty, lease, 'cancel-1')
        mid = m.get('mission_id')
        d.check('cancel_target_moving', bool(f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)), (st, f.status(mid)))
        tc = time.time()
        st, c = f.api('POST', f'/missions/{mid}/cancel', 'admin', {})
        accepted_status = c.get('status')
        fin = f.terminal(mid, 20)
        d.spin(2.0)
        last = max((t for t, _, _ in d.nonzero(since=tc)), default=tc)
        d.check('cancel_request_then_confirmed_canceled', accepted_status == 'CANCELING' and fin.get('status') == 'CANCELED',
                (accepted_status, fin.get('status'), fin.get('detail')))
        d.check('web_cancel_stops_motion', last - tc < 1.5, f'last_nonzero_after_cancel_ms={(last - tc) * 1000:.0f}')
        # Lease 반환 → 진행 임무 취소
        d.wait_armed(f, lease)
        tx, ty = d.other_end()
        t0 = time.time()
        st, m = f.mission(tx, ty, lease, 'lease-1')
        mid = m.get('mission_id')
        d.check('lease_target_moving', bool(f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)), (st, m))
        tl = time.time()
        f.api('POST', '/robots/limo/lock', 'admin', {'action': 'release'})
        fin = f.terminal(mid, 20)
        d.spin(2.0)
        last = max((t for t, _, _ in d.nonzero(since=tl)), default=tl)
        d.check('lease_loss_cancels_and_stops', fin.get('status') == 'CANCELED' and last - tl < 5.0,
                (fin.get('status'), fin.get('detail'), f'{(last - tl) * 1000:.0f} ms'))
        # Fleet 서버 무응답(프로세스 정지 = 연결은 살아 있고 응답이 없음). 종료(연결 거부)와 다른 경로다.
        # 판정 기준: 기존 Agent의 disconnect_cancel_after_s 3.0 s + 상태 보고 주기 0.5 s. 원시 측정값을 함께 남긴다.
        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 120})
        lease = lease.get('lease', lease)
        d.wait_armed(f, lease)
        tx, ty = d.other_end()
        t0 = time.time()
        st, m = f.mission(tx, ty, lease, 'hang-1')
        mid = m.get('mission_id')
        d.check('hang_target_moving', bool(f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)), (st, m))
        th = time.time()
        os.killpg(f.server.pid, signal.SIGSTOP)
        try:
            d.spin(12.0)
        finally:
            os.killpg(f.server.pid, signal.SIGCONT)
        last = max((t for t, _, _ in d.nonzero(since=th)), default=th)
        d.check('fleet_hang_stops_within_disconnect_budget', last - th <= 3.5,
                f'last_nonzero_after_server_stop_ms={(last - th) * 1000:.0f}; gate={d.gate["last_invalidation"]}')
        d.spin(8.0)
        t1 = time.time()
        d.spin(4.0)
        hung = f.status(mid)
        d.check('hang_mission_not_resumed', hung.get('status') not in ('SUCCEEDED', 'EXECUTING') and not d.nonzero(since=t1),
                (hung.get('status'), hung.get('detail'), len(d.nonzero(since=t1))))
        # Fleet 서버 재시작
        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 120})
        lease = lease.get('lease', lease)
        # Watchdog 감시 구성: 2 s 넘는 Watchdog 차단은 Edge Gate를 래치한다. 계약상 LIMO 로컬 해제만 푼다.
        if not local_reset_after_latch(d, f, lease, mid):
            return
        d.wait_armed(f, lease)
        tx, ty = d.other_end()
        t0 = time.time()
        st, m = f.mission(tx, ty, lease, 'restart-1')
        mid = m.get('mission_id')
        if not d.check('restart_target_moving', bool(f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)), (st, m)):
            return                       # 움직이지 않으면 이후의 '정지·무재개' 항목은 의미가 없다(통과로 세지 않는다)
        tr = time.time()
        f.stop(f.server, signal.SIGKILL)
        d.spin(8.0)
        last = max((t for t, _, _ in d.nonzero(since=tr)), default=tr)
        d.check('fleet_death_stops_motion', last - tr < 5.0, f'last_nonzero_after_server_kill_ms={(last - tr) * 1000:.0f}; gate={d.gate["last_invalidation"]}')
        d.check('server_restarted', f.start_server(), '')
        d.spin(6.0)
        t1 = time.time()
        old = f.status(mid)
        d.spin(8.0)
        d.check('old_mission_not_replayed_after_restart', old.get('status') not in ('SUCCEEDED', 'QUEUED', 'DISPATCHED', 'ACCEPTED', 'EXECUTING')
                and not d.nonzero(since=t1), (old.get('status'), old.get('detail'), len(d.nonzero(since=t1))))
        st, r = f.mission(0.6, 0.0, lease, 'after-restart')
        d.check('new_mission_after_restart_reports_state', st in (201, 409), (st, r.get('status') or r))
        # 재시작 뒤 복구: 래치 해제만으로는 움직이지 않고, 새 Lease·arm·임무로만 이동한다.
        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire', 'ttl_s': 120})
        lease = lease.get('lease', lease)
        if not local_reset_after_latch(d, f, lease, mid):
            return
        if not d.wait_armed(f, lease):
            return
        d.spin(2.0)
        d.check('no_motion_before_new_mission_after_restart', not d.nonzero(since=time.time() - 2.0), '')
        tx, ty = d.other_end()
        t0 = time.time()
        st, m = f.mission(tx, ty, lease, 'recovery-1')
        if not d.check('new_mission_after_restart_moves', bool(f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)), (st, m)):
            return
        f.api('POST', f"/missions/{m.get('mission_id')}/cancel", 'admin', {})
        f.terminal(m.get('mission_id'), 20)
        st, r = f.op('disarm')
        d.check('web_disarm', st == 202 and r.get('status') == 'SUCCEEDED', (st, r))
        t2 = time.time()
        d.spin(3.0)
        d.check('no_motion_at_end', not d.nonzero(since=t2), len(d.nonzero(since=t2)))
        # 게이트 연결을 끈 서버(D4 기본값)는 같은 요청을 닫는다
        f.stop(f.server)
        f.start_server(gate=False)
        f.wait(lambda: f.robot().get('online'), 20)
        st, lease = f.api('POST', '/robots/limo/lock', 'admin', {'action': 'acquire'})
        st2, r = f.api('POST', '/robots/limo/distributed-op', 'admin', {'op': 'arm', 'lease_epoch': 1})
        d.check('default_server_keeps_d4_block', st2 == 409 and 'central_goal_gate_unavailable' in json.dumps(r), (st, st2, r))
    finally:
        try:
            ev = f.api('GET', '/dashboard', 'admin')[1].get('events', [])
            json.dump(ev, open(os.path.join(out, 'fleet_events.json'), 'w'), ensure_ascii=False, indent=1)
        except Exception:
            pass
        f.close()
