"""Phase 4 (2026-11-21): robot-side service supervisor - SSH-free start, readiness, bounded restarts, predefined web actions.

    python3 -m limo_robot_agent.supervisor --config <supervisor.json>

The ONLY source of command lines is the local config file on the robot (root of trust). The Fleet Server can name a service and
one of ACTIONS; it can never send a command, argument, path or environment. systemd (or any init) starts just this process
(see fleet_control/deploy/systemd/limo-supervisor.service, not installed anywhere by this repo).

Config (JSON):
  robot_id, server_url, token_file          identity: the robot's existing agent token (robot-scoped, not an operator token)
  report_period_s (1.0)
  services: [ {name, cmd: [argv...] | "shell string run with bash -lc" , env: {}, cwd, after: [names], start_delay_s,
               ready: {after_s, topics: [..]}, restart: {max, window_s, backoff_s}, required: true,
               actions: ["start","stop","restart","retry"]} ]   (listed in start order; `after` must be READY first)
  ros_probe: {domain_id, localhost_only, topics: {"/scan": {"type": "sensor_msgs/msg/LaserScan", "max_age_s": 1.0}, ...}}

`restart_with: [names]` restarts this service whenever one of those services restarts, exits or is stopped (Gate stack ->
Watchdog + Agent). Service states: WAITING (dependency not READY) -> STARTING -> RUNNING (process up) -> READY (probe ok) ; exit -> BACKOFF ->
restart (at most `max` in `window_s`) else FAILED (stays down until an operator `retry`); STOPPED by an operator `stop`.
[d43 후보, 2026-12-05] 추가한 설정 키(서버·웹 변경 없음):
  autostart: false   부팅 때 STOPPED 로 시작한다. 운영자의 start 가 있어야 뜬다(스택·구동 계열에 쓴다).
  group: "name"      같은 group 은 동시에 하나만. 다른 하나가 STOPPED/FAILED 가 아니면 start/retry 를 거부한다(맵핑↔NAV 배타).
  requires_arm: "path"  로컬 사용자가 이번 부팅에 만든 확인 파일(내용 = /proc/sys/kernel/random/boot_id)이 있어야 start/retry/restart/자동 재시작.
                     웹은 이 파일을 만들 수 없다. 모터 출력이 있는 서비스에 쓴다.
  autostart 가 false 이거나 requires_arm 이 있는 서비스는 비정상 종료 뒤 자동 재시작하지 않는다(FAILED, 운영자 retry).
  한 로봇에 감독 프로세스 하나: <log_dir>/supervisor.lock 을 flock 한다.
[d43 후보 2, 2026-12-05 보완]
  * requires_arm 확인 파일은 '한 번 시작에 한 번' 쓴다. 시작하면 그 파일의 (mtime, inode, 내용)을 사용 처리해 기록하고,
    다시 시작하려면 로봇에서 사용자가 새로 써야 한다. 웹의 stop→start 나 감독·Agent 재시작으로 안전 래치를 지우고 구동 스택을 올릴 수 없다.
  * ros_probe 의 /safety/status 가 latched=true 를 보이면 그 시각을 <log_dir>/latch.jsonl 에 남기고, 그보다 먼저 쓴 확인 파일은 무효다.
  * 감독 프로세스가 강제 종료돼 남은 자식 프로세스 그룹은 다음 감독 프로세스가 <log_dir>/children.jsonl 로 찾아 FAILED(orphan)로 보고한다.
    그동안 같은 group 시작은 거부하고, 운영자의 stop 만 그 그룹을 끝낸다.
Safety: this process starts processes, nothing else. It never publishes a ROS message, never touches /cmd_vel*, never
starts a mapping / navigation session and never clears a Gate latch. A restarted Gate or Agent goes through the existing
boot-change reconciliation on the server (admin recovery), exactly as after a manual restart.
"""
import argparse, fcntl, json, os, re, signal, socket, subprocess, threading, time, urllib.error, urllib.request, uuid

ACTIONS = ('start', 'stop', 'restart', 'retry')


def boot_text():
    with open('/proc/sys/kernel/random/boot_id') as f:
        return f.read().strip()


def group_members(pgid, since_ticks):
    """pgid 그룹에 남은 프로세스(좀비 제외) 중 기록한 시작 시각 이후에 생긴 것. /proc/<pid>/stat 의 5번째=pgrp, 22번째=starttime."""
    out = []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            with open(f'/proc/{d}/stat') as f:
                rest = f.read().rsplit(')', 1)[1].split()
        except OSError:
            continue
        if rest[0] != 'Z' and int(rest[2]) == pgid and int(rest[19]) >= since_ticks:
            out.append(int(d))
    return out


def append_line(path, data):
    with open(path, 'a') as f:
        f.write(json.dumps(data) + '\n'); f.flush(); os.fsync(f.fileno())


def read_lines(path):
    out = []
    try:
        with open(path) as f:
            for line in f:
                try: out.append(json.loads(line))
                except ValueError: pass
    except OSError:
        pass
    return out


class Service:
    def __init__(self, spec, log_dir):
        self.spec, self.name = spec, spec['name']
        self.after = list(spec.get('after', []))
        self.restart_with = list(spec.get('restart_with', []))   # services whose restart / stop must also restart this one
        r = spec.get('restart') or {}
        self.max_restarts, self.window_s, self.backoff_s = int(r.get('max', 3)), float(r.get('window_s', 120)), float(r.get('backoff_s', 3))
        rd = spec.get('ready') or {}
        self.ready_after_s, self.ready_topics = float(rd.get('after_s', 2.0)), list(rd.get('topics', []))
        self.required = spec.get('required', True) is not False
        self.allowed = [a for a in spec.get('actions', ACTIONS) if a in ACTIONS]
        self.proc = None; self.state = 'WAITING'; self.since = time.time(); self.detail = ''; self.restarts = []; self.last_exit = None
        self.backoff_until = 0.0; self.started_mono = None; self.operator_stopped = False; self.log_dir = log_dir; self.n_start = 0
        self.group = spec.get('group'); self.requires_arm = spec.get('requires_arm')
        self.autostart = spec.get('autostart', True) is not False
        if not self.autostart:
            self.state, self.detail = 'STOPPED', 'manual start only'
        self.orphan = None                       # (pgid, start_ticks): 이전 감독 프로세스가 남긴 그룹
        self.latch_wall = 0.0

    def arm_key(self):
        """이번 부팅의 확인 파일이면 (mtime_ns, inode, 내용), 아니면 None."""
        try:
            path = os.path.expanduser(self.requires_arm)
            st = os.stat(path)
            with open(path) as f:
                text = f.read().strip()
            return [st.st_mtime_ns, st.st_ino, text] if text == boot_text() else None
        except OSError:
            return None

    def armed(self):
        # 학습 메모: '파일이 있다'만 보면 한 번의 확인이 몇 번의 재시작에도 통한다. 사용한 확인과 래치보다 오래된 확인은 버린다.
        if not self.requires_arm:
            return True
        key = self.arm_key()
        if key is None or key[0] / 1e9 <= self.latch_wall:
            return False
        return not any(r.get('key') == key for r in read_lines(os.path.join(self.log_dir, 'arm_used.jsonl')))

    def last_log_line(self):
        try:
            with open(os.path.join(self.log_dir, f'{self.name}.{self.n_start - 1}.log'), 'rb') as f:
                f.seek(0, 2); f.seek(max(0, f.tell() - 2000))
                lines = [x.strip() for x in f.read().decode('utf-8', 'replace').splitlines() if x.strip()]
        except OSError:
            return ''
        line = lines[-1] if lines else ''
        # 토큰·키처럼 보이는 긴 문자열은 웹으로 보내지 않는다
        return re.sub(r'[A-Za-z0-9_\-]{24,}', '<redacted>', line)[:90]

    def set(self, state, detail=''):
        if state != self.state or detail != self.detail:
            self.state, self.detail, self.since = state, detail, time.time()

    def start(self):
        cmd = self.spec['cmd']
        argv = ['bash', '-lc', cmd] if isinstance(cmd, str) else [str(x) for x in cmd]
        env = dict(os.environ, **{k: str(v) for k, v in (self.spec.get('env') or {}).items()})
        if self.requires_arm:
            # 실행 전에 사용 처리한다(기록에 실패하면 시작하지 않는다)
            append_line(os.path.join(self.log_dir, 'arm_used.jsonl'), {'service': self.name, 'key': self.arm_key(), 't': time.time()})
        log = open(os.path.join(self.log_dir, f'{self.name}.{self.n_start}.log'), 'ab'); self.n_start += 1
        self.proc = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, cwd=self.spec.get('cwd'),
                                     env=env, start_new_session=True)
        log.close()                                                   # the child keeps its own descriptor
        with open(f'/proc/{self.proc.pid}/stat') as f:
            ticks = int(f.read().rsplit(')', 1)[1].split()[19])
        append_line(os.path.join(self.log_dir, 'children.jsonl'), {'service': self.name, 'pgid': self.proc.pid, 'ticks': ticks, 'boot': boot_text()})
        self.started_mono = time.monotonic(); self.set('RUNNING', f'pid {self.proc.pid}')

    def stop(self, grace=8.0):
        if self.orphan:
            self.stop_orphan(grace); return
        p = self.proc
        if p is None or p.poll() is not None:
            self.proc = None; return
        self.set('STOPPING')
        for sig, wait in ((signal.SIGINT, grace), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
            try: os.killpg(p.pid, sig)
            except ProcessLookupError: break
            try: p.wait(wait); break
            except subprocess.TimeoutExpired: continue
        self.proc = None

    def stop_orphan(self, grace):
        pgid, ticks = self.orphan
        self.set('STOPPING', f'orphan group {pgid}')
        for sig, wait in ((signal.SIGINT, grace), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
            if not group_members(pgid, ticks): break
            try: os.killpg(pgid, sig)
            except ProcessLookupError: break
            end = time.monotonic() + wait
            while group_members(pgid, ticks) and time.monotonic() < end: time.sleep(0.1)
        if not group_members(pgid, ticks): self.orphan = None

    def view(self):
        return {'name': self.name, 'state': self.state, 'pid': self.proc.pid if self.proc and self.proc.poll() is None else None,
                'restarts': len(self.restarts), 'last_exit': self.last_exit, 'since': round(self.since, 1), 'detail': self.detail[:160],
                'required': self.required, 'actions': self.allowed}


class RosProbe:
    """Read-only freshness of configured topics (never a velocity topic). Runs in its own thread; ages in seconds."""
    def __init__(self, cfg):
        self.cfg = cfg or {}; self.seen = {}; self.payload = {}; self.ok = False; self.error = None
        topics = self.cfg.get('topics') or {}
        if any('cmd_vel' in t for t in topics):
            raise ValueError('the probe must not subscribe a velocity topic')
        if topics: threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        try:
            if self.cfg.get('domain_id') is not None: os.environ['ROS_DOMAIN_ID'] = str(self.cfg['domain_id'])
            if self.cfg.get('localhost_only'): os.environ['ROS_LOCALHOST_ONLY'] = '1'
            import importlib, rclpy
            from rclpy.qos import qos_profile_sensor_data
            rclpy.init(); node = rclpy.create_node('fleet_supervisor_probe')
            for topic, spec in self.cfg['topics'].items():
                pkg, _, typ = spec['type'].split('/')
                cls = getattr(importlib.import_module(f'{pkg}.msg'), typ)
                def cb(m, t=topic, keep=spec.get('json_keys')):
                    self.seen[t] = time.monotonic()
                    if keep:
                        try:
                            d = json.loads(m.data); self.payload[t] = {k: d.get(k) for k in keep}
                        except Exception: pass
                node.create_subscription(cls, topic, cb, qos_profile_sensor_data if spec.get('sensor_qos', True) else 10)
            self.ok = True
            rclpy.spin(node)
        except Exception as e:
            self.error = f'{type(e).__name__}: {e}'[:200]

    def age(self, topic):
        t = self.seen.get(topic)
        return None if t is None else time.monotonic() - t

    def view(self):
        out = {}
        for topic, spec in (self.cfg.get('topics') or {}).items():
            a = self.age(topic)
            out[topic] = {'age_s': None if a is None else round(a, 2), 'max_age_s': spec.get('max_age_s', 1.0), **({'last': self.payload[topic]} if topic in self.payload else {})}
        return {'probe_ok': self.ok, 'error': self.error, 'topics': out}


class Supervisor:
    def __init__(self, cfg, log_dir):
        self.cfg = cfg; self.boot_id = uuid.uuid4().hex[:12]; self.log_dir = log_dir
        names = [s['name'] for s in cfg['services']]
        if len(names) != len(set(names)): raise ValueError('duplicate service names')
        for s in cfg['services']:
            for d in s.get('after', []):
                if d not in names[:names.index(s['name'])]: raise ValueError(f"{s['name']}: dependency {d} must be listed before it")
        self.lock_file = open(os.path.join(log_dir, 'supervisor.lock'), 'a')
        try:
            fcntl.flock(self.lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            raise SystemExit('another supervisor already holds ' + os.path.join(log_dir, 'supervisor.lock'))
        self.services = [Service(s, log_dir) for s in cfg['services']]
        self.by_name = {s.name: s for s in self.services}
        self.probe = RosProbe(cfg.get('ros_probe'))
        self.find_orphans()
        latches = read_lines(os.path.join(log_dir, 'latch.jsonl'))
        self.latched_seen = False
        for s in self.services: s.latch_wall = max([x.get('t', 0.0) for x in latches] or [0.0])
        self.results, self.lock, self.stop_evt = [], threading.Lock(), threading.Event()
        self.token = open(os.path.expanduser(cfg['token_file'])).read().strip()
        self.events = open(os.path.join(log_dir, 'supervisor_events.jsonl'), 'a', buffering=1)
        self.server_ok = False; self.last_report_error = None; self.t0 = time.monotonic()
        self.event('supervisor_start', boot_id=self.boot_id, services=names)

    def find_orphans(self):
        last = {}
        for r in read_lines(os.path.join(self.log_dir, 'children.jsonl')):
            last[r.get('service')] = r
        for name, r in last.items():
            s = self.by_name.get(name)
            if s and r.get('boot') == boot_text() and group_members(r['pgid'], r['ticks']):
                s.orphan = (r['pgid'], r['ticks'])
                s.set('FAILED', f"orphan process group {r['pgid']} left by a previous supervisor; stop it first")

    def watch_latch(self):
        """Gate 래치를 본 시각을 남긴다. 이 파일은 감독 프로세스가 지우거나 되돌리지 않는다."""
        last = self.probe.payload.get('/safety/status') or {}
        age = self.probe.age('/safety/status')
        latched = age is not None and age < 2.0 and last.get('latched') is True
        if latched and not self.latched_seen:
            t = time.time()
            append_line(os.path.join(self.log_dir, 'latch.jsonl'), {'t': t, 'reason': str(last.get('reason'))[:120]})
            for s in self.services: s.latch_wall = t
            self.event('gate_latch_seen', reason=str(last.get('reason'))[:120])
        if age is not None and age < 2.0:
            self.latched_seen = latched

    def event(self, kind, **d):
        self.events.write(json.dumps({'t': round(time.time(), 3), 'kind': kind, **d}) + '\n')

    # ------------------------------------------------------------------ service loop
    def ready_check(self, s):
        if s.proc is None or s.proc.poll() is not None: return False
        if time.monotonic() - s.started_mono < s.ready_after_s: return False
        for t in s.ready_topics:
            a = self.probe.age(t)
            limit = ((self.cfg.get('ros_probe') or {}).get('topics') or {}).get(t, {}).get('max_age_s', 1.0)
            if a is None or a > limit: return False
        return True

    def cascade(self, name, why):
        """Services that declare `restart_with: [name]` are restarted (after `name` is READY again). Used for the Gate stack: a new
        Gate boot needs a fresh Watchdog and Agent (the running Agent latches a Gate boot change by design, tests/nav_e2e
        ensure_nav2). Start order (`after`) alone never restarts anything: a Watchdog restart does not restart the Agent."""
        for d in self.services:
            if name in d.restart_with and d.state not in ('STOPPED', 'FAILED', 'WAITING'):
                d.stop(); d.restarts = []
                d.set('WAITING' if d.autostart and not d.requires_arm else 'STOPPED', f'{why}: {name} restarted')
                self.event('service_cascade', service=d.name, because=name)
                self.cascade(d.name, why)

    def step(self):
        self.watch_latch()
        now = time.monotonic()
        for s in self.services:
            if s.state in ('STOPPED', 'FAILED', 'STOPPING'):
                continue
            if s.proc is not None and s.proc.poll() is not None:            # unexpected exit
                code = s.proc.returncode; s.proc = None; s.last_exit = {'code': code, 't': round(time.time(), 1)}
                s.restarts = [t for t in s.restarts if now - t < s.window_s]
                manual = not s.autostart or s.requires_arm
                if manual or len(s.restarts) >= s.max_restarts:
                    why = 'manual-start service: no automatic restart' if manual else f'{len(s.restarts) + 1} times in {s.window_s:.0f} s'
                    s.set('FAILED', f'exited ({code}); {why}; log: {s.last_log_line()}')
                    self.event('service_failed', service=s.name, code=code, restarts=len(s.restarts))
                    self.cascade(s.name, 'dependency failed')
                    continue
                s.restarts.append(now); s.backoff_until = now + s.backoff_s
                s.set('BACKOFF', f'exited ({code}); restart in {s.backoff_s:.0f} s'); self.event('service_exit', service=s.name, code=code)
                self.cascade(s.name, 'dependency exited')
                continue
            if s.state == 'BACKOFF' and now < s.backoff_until:
                continue
            if s.proc is None:
                delay = float(s.spec.get('start_delay_s', 0))       # first start only (test hook for a slow sensor / DDS)
                if s.n_start == 0 and now - self.t0 < delay:
                    s.set('WAITING', f'start delay {delay:.0f} s'); continue
                blockers = [d for d in s.after if self.by_name[d].state != 'READY']
                if blockers:
                    s.set('WAITING', 'waiting for ' + ', '.join(blockers)); continue
                if not s.armed():
                    s.set('STOPPED', 'refused: local arm file for this boot is missing'); self.event('service_refused', service=s.name, why='not armed')
                    continue
                other = self.group_busy(s)
                if other:
                    s.set('STOPPED', f'refused: {other} in group {s.group} is active'); self.event('service_refused', service=s.name, why=other)
                    continue
                s.set('STARTING'); self.event('service_start', service=s.name, attempt=len(s.restarts))
                try: s.start()
                except Exception as e:
                    s.set('FAILED', f'start failed: {type(e).__name__}: {e}'[:160]); self.event('service_failed', service=s.name, error=str(e)[:160])
                continue
            if s.state == 'RUNNING' and self.ready_check(s):
                s.set('READY', ''); self.event('service_ready', service=s.name)
            elif s.state == 'READY' and not self.ready_check(s):
                s.set('RUNNING', 'readiness probe lost'); self.event('service_unready', service=s.name)

    def group_busy(self, s):
        if not s.group:
            return None
        for d in self.services:
            if d.group == s.group and d.orphan:
                return d.name + ' (orphan)'
            if d is not s and d.group == s.group and (d.proc is not None or d.state not in ('STOPPED', 'FAILED')):
                return d.name
        return None

    def apply(self, a):
        s = self.by_name.get(a.get('service'))
        if s is None or a.get('action') not in ACTIONS or a['action'] not in s.allowed:
            return False, 'not allowed by the local configuration'
        act = a['action']
        if act == 'stop':
            s.stop()
            if s.orphan: s.set('FAILED', f'orphan group {s.orphan[0]} did not exit'); return False, 'orphan processes remain'
            s.set('STOPPED', 'stopped by operator'); self.cascade(s.name, 'dependency stopped'); return True, 'stopped'
        if act in ('start', 'retry', 'restart'):
            if s.orphan: return False, 'refused: stop the orphan process group first'
            if not s.armed(): return False, 'refused: local arm file for this boot is missing'
            other = self.group_busy(s)
            if other: return False, f'refused: stop {other} first (group {s.group})'
        if act == 'restart':
            s.stop(); s.restarts = []; s.set('WAITING', 'restart requested'); self.cascade(s.name, 'dependency restart'); return True, 'restarting'
        if act in ('start', 'retry'):
            if s.state not in ('STOPPED', 'FAILED'): return False, f'service is {s.state}'
            s.restarts = []; s.set('WAITING', f'{act} requested'); return True, 'starting'
        return False, 'unknown action'

    # ------------------------------------------------------------------ server link
    def report(self):
        body = {'robot_id': self.cfg['robot_id'], 'boot_id': self.boot_id, 'services': [s.view() for s in self.services],
                'ros': self.probe.view(), 'host': {'name': socket.gethostname(), 'uptime_s': round(time.monotonic(), 1)},
                'action_results': self.results[:16]}
        req = urllib.request.Request(self.cfg['server_url'].rstrip('/') + '/api/v1/agent/supervisor', data=json.dumps(body).encode(), method='POST',
                                     headers={'Authorization': 'Bearer ' + self.token, 'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=3) as r: resp = json.loads(r.read())
            self.results = []
            if not self.server_ok: self.event('server_connected', server_boot=resp.get('server_boot_id'))
            self.server_ok = True; self.last_report_error = None
            for a in resp.get('actions') or []:
                ok, detail = self.apply(a); self.results.append({'action_id': a.get('action_id'), 'ok': ok, 'detail': detail})
                self.event('service_action', service=a.get('service'), action=a.get('action'), ok=ok, detail=detail)
        except (urllib.error.URLError, OSError, ValueError) as e:
            if self.server_ok: self.event('server_lost', error=str(e)[:120])
            self.server_ok = False; self.last_report_error = str(e)[:120]      # services keep running; nothing moves the robot

    def run(self):
        period = float(self.cfg.get('report_period_s', 1.0)); next_report = 0.0
        while not self.stop_evt.is_set():
            self.step()
            if time.monotonic() >= next_report:
                self.report(); next_report = time.monotonic() + period
            self.stop_evt.wait(0.2)
        for s in reversed(self.services):
            if not s.orphan: s.stop()                                  # reverse start order
        self.event('supervisor_stop')


def check_config(cfg):
    """Static validation only (nothing is started): names unique, dependencies listed earlier, actions known, probe safe."""
    errs, names = [], []
    for k in ('robot_id', 'server_url', 'token_file', 'services'):
        if k not in cfg: errs.append(f'missing {k}')
    for s in cfg.get('services', []):
        n = s.get('name')
        if not n or n in names: errs.append(f'bad or duplicate service name {n!r}')
        if not s.get('cmd'): errs.append(f'{n}: cmd missing')
        for d in s.get('after', []):
            if d not in names: errs.append(f'{n}: dependency {d} must be listed before it')
        for d in s.get('restart_with', []):
            if d not in names: errs.append(f'{n}: restart_with {d} must be listed before it')
        bad = [a for a in s.get('actions', ACTIONS) if a not in ACTIONS]
        if bad: errs.append(f'{n}: unknown actions {bad}')
        if s.get('requires_arm') and s.get('autostart', True) is not False: errs.append(f'{n}: requires_arm needs autostart false')
        if s.get('group') and s.get('autostart', True) is not False: errs.append(f'{n}: grouped service needs autostart false')
        names.append(n)
    if any('cmd_vel' in t for t in ((cfg.get('ros_probe') or {}).get('topics') or {})): errs.append('ros_probe must not subscribe a velocity topic')
    return errs


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--config', required=True); ap.add_argument('--log-dir'); ap.add_argument('--check', action='store_true')
    a = ap.parse_args()
    cfg = json.load(open(a.config))
    if a.check:
        errs = check_config(cfg); print(json.dumps({'ok': not errs, 'errors': errs, 'services': [s.get('name') for s in cfg.get('services', [])]}))
        raise SystemExit(1 if errs else 0)
    log_dir = a.log_dir or cfg.get('log_dir') or os.path.join(os.path.dirname(os.path.abspath(a.config)), 'supervisor_logs')
    os.makedirs(log_dir, exist_ok=True)
    errs = check_config(cfg)
    if errs: raise SystemExit('bad config: ' + '; '.join(errs))
    sup = Supervisor(cfg, log_dir)
    signal.signal(signal.SIGTERM, lambda *_: sup.stop_evt.set()); signal.signal(signal.SIGINT, lambda *_: sup.stop_evt.set())
    sup.run()


if __name__ == '__main__':
    main()
