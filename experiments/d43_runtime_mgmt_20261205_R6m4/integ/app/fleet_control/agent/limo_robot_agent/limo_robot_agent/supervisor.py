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
[d43 통합 후보, 2026-12-05 2차]
  * 서비스마다 환경변수 CAPSTONE_SVC_TOKEN 을 새로 준다. 자식이 setsid·nohup 으로 그룹을 벗어나도 이 값은 물려받으므로
    /proc/<pid>/environ 로 찾는다. 한계: 환경을 지운 자식(env -i)과 다른 사용자(root) 프로세스는 못 찾는다(systemd cgroup 이 필요).
  * 정지 결과를 단계로 나눈다: process_exit=confirmed|failed|unknown. 모터 정지(motor_stop)와 임무 취소(mission_cancel)는 이 프로세스가
    확인할 수 없어 not_measured / not_handled 로만 보고한다.
  * 잔존 프로세스가 있거나 프로세스 조사가 안 되면 어떤 서비스도 새로 시작하지 않고, 그 전에 쓴 구동 확인 파일은 무효로 한다.
  * 보고마다 'Agent 프로세스가 이 호스트에 있는가'(agent_scan)를 싣는다. 서버는 이 조사가 새롭고 연속일 때만 '부재'로 본다.
  * 서비스의 conflicts(명령줄 정규식)·exclusive_devices(장치 경로)에 걸리는 외부 프로세스가 있으면 시작을 거부한다.
Safety: this process starts processes, nothing else. It never publishes a ROS message, never touches /cmd_vel*, never
starts a mapping / navigation session and never clears a Gate latch. A restarted Gate or Agent goes through the existing
boot-change reconciliation on the server (admin recovery), exactly as after a manual restart.
"""
import argparse, fcntl, json, os, re, signal, socket, subprocess, threading, time, urllib.error, urllib.request, uuid

ACTIONS = ('start', 'stop', 'restart', 'retry')


def boot_text():
    with open('/proc/sys/kernel/random/boot_id') as f:
        return f.read().strip()


TOKEN_ENV = 'CAPSTONE_SVC_TOKEN'
AGENT_PATTERNS = (r'\bagent_node\b',)


def scan_processes():
    """/proc 한 번 훑기. 반환 (ok, [프로세스]). ok 는 '자기 자신이 읽혔다'는 양성 대조가 통과했을 때만 True(빈 결과를 '없음'으로 보지 않는다)."""
    out, me, seen_self = [], os.getpid(), False
    try:
        names = os.listdir('/proc')
    except OSError:
        return False, []
    for d in names:
        if not d.isdigit():
            continue
        try:
            with open(f'/proc/{d}/stat') as f:
                rest = f.read().rsplit(')', 1)[1].split()
            with open(f'/proc/{d}/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode('utf-8', 'replace').strip()
        except (OSError, IndexError):
            continue                              # 훑는 사이에 끝난 프로세스
        token = None
        try:
            with open(f'/proc/{d}/environ', 'rb') as f:
                for item in f.read().split(b'\0'):
                    if item.startswith(TOKEN_ENV.encode() + b'='):
                        token = item.split(b'=', 1)[1].decode('ascii', 'replace')
        except OSError:
            pass                                  # 다른 사용자 프로세스
        pid = int(d)
        if pid == me:
            seen_self = bool(cmd); continue
        if rest[0] == 'Z':
            continue
        out.append({'pid': pid, 'pgrp': int(rest[2]), 'ticks': int(rest[19]), 'cmd': cmd, 'token': token})
    return seen_self, out


def holders(devices):
    """장치 파일을 열고 있는 (같은 사용자에게 보이는) 프로세스."""
    want = {os.path.realpath(os.path.expanduser(x)) for x in devices}
    found = []
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == os.getpid():
            continue
        try:
            for fd in os.listdir(f'/proc/{d}/fd'):
                if os.readlink(f'/proc/{d}/fd/{fd}') in want:
                    found.append(int(d)); break
        except OSError:
            continue
    return found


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
        self.tracks = []                         # 아직 '다 끝남'을 확인하지 못한 실행: (pgid, start_ticks, token)
        self.residual = None                     # None | 'failed'(남은 프로세스) | 'unknown'(조사 불가)
        self.latch_wall = 0.0
        self.safe_stop = spec.get('safe_stop') is True
        self.stop_grace = float(spec.get('stop_grace_s', 8.0))
        self.conflicts = [re.compile(x) for x in spec.get('conflicts', [])]
        self.devices = list(spec.get('exclusive_devices', []))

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
        token = f'{self.name}:{uuid.uuid4().hex}'
        env[TOKEN_ENV] = token
        if self.requires_arm:
            # 실행 전에 사용 처리한다(기록에 실패하면 시작하지 않는다)
            append_line(os.path.join(self.log_dir, 'arm_used.jsonl'), {'service': self.name, 'key': self.arm_key(), 't': time.time()})
        log = open(os.path.join(self.log_dir, f'{self.name}.{self.n_start}.log'), 'ab'); self.n_start += 1
        self.proc = subprocess.Popen(argv, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, cwd=self.spec.get('cwd'),
                                     env=env, start_new_session=True)
        log.close()                                                   # the child keeps its own descriptor
        with open(f'/proc/{self.proc.pid}/stat') as f:
            ticks = int(f.read().rsplit(')', 1)[1].split()[19])
        self.tracks.append((self.proc.pid, ticks, token))
        append_line(os.path.join(self.log_dir, 'children.jsonl'),
                    {'service': self.name, 'pgid': self.proc.pid, 'ticks': ticks, 'boot': boot_text(), 'token': token})
        self.started_mono = time.monotonic(); self.set('RUNNING', f'pid {self.proc.pid}')

    def members(self):
        """이 서비스의 실행에 속한 살아 있는 프로세스. (조사 성공 여부, 목록)"""
        ok, procs = scan_processes()
        out = [p for p in procs if any(p['token'] == tok or (p['pgrp'] == pg and p['ticks'] >= t) for pg, t, tok in self.tracks)]
        return ok, out

    def verify_gone(self, wait_s):
        """wait_s 안에 두 번 연속 '남은 것 없음'이면 'confirmed'. 남으면 'failed', 조사 자체가 안 되면 'unknown'."""
        end, empty = time.monotonic() + wait_s, 0
        while True:
            if self.proc is not None:
                self.proc.poll()
            ok, left = self.members()
            alive = self.proc is not None and self.proc.poll() is None
            empty = empty + 1 if ok and not left and not alive else 0
            if empty >= 2:
                return 'confirmed', []
            if time.monotonic() >= end and empty == 0:
                return ('unknown' if not ok else 'failed'), left
            time.sleep(0.1)

    def forget(self):
        for _, _, token in self.tracks:
            append_line(os.path.join(self.log_dir, 'children.jsonl'), {'service': self.name, 'token': token, 'clean': True, 'boot': boot_text()})
        self.tracks, self.residual, self.proc = [], None, None

    def mark_residual(self, result, left):
        self.residual = result
        if self.proc is not None and self.proc.poll() is not None:
            self.proc = None
        what = f'{len(left)} orphan process(es) remain' if result == 'failed' else 'process state unknown (orphan check failed)'
        self.set('FAILED', f'{what}; new starts are blocked until stop is confirmed')

    def stop(self, grace=None):
        """반환: 'confirmed' | 'failed' | 'unknown'. 먼저 주 프로세스 그룹에 SIGINT(기존 정지 스크립트가 일할 시간), 그다음 남은 것에 직접."""
        if self.proc is None and not self.tracks:
            return 'confirmed'
        grace = self.stop_grace if grace is None else grace
        self.set('STOPPING')
        result, left = 'failed', []
        for sig, wait, everyone in ((signal.SIGINT, grace, False), (signal.SIGINT, 3.0, True), (signal.SIGTERM, 3.0, True), (signal.SIGKILL, 2.0, True)):
            if self.proc is not None and self.proc.poll() is None:
                try: os.killpg(self.proc.pid, sig)
                except OSError: pass
            if everyone or self.proc is None or self.proc.poll() is not None:
                for p in self.members()[1]:
                    try: os.kill(p['pid'], sig)
                    except OSError: pass
            result, left = self.verify_gone(wait)
            if result == 'confirmed':
                self.forget(); return result
        self.mark_residual(result, left)
        return result

    def view(self):
        return {'name': self.name, 'state': self.state, 'pid': self.proc.pid if self.proc and self.proc.poll() is None else None,
                'restarts': len(self.restarts), 'last_exit': self.last_exit, 'since': round(self.since, 1), 'detail': self.detail[:160],
                'required': self.required, 'actions': self.allowed, 'safe_stop': self.safe_stop, 'residual': self.residual}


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
        self.seq = 0
        self.events = open(os.path.join(log_dir, 'supervisor_events.jsonl'), 'a', buffering=1)
        self.find_orphans()
        latches = read_lines(os.path.join(log_dir, 'latch.jsonl'))
        self.latched_seen = False
        for s in self.services: s.latch_wall = max([x.get('t', 0.0) for x in latches] or [0.0])
        self.results, self.lock, self.stop_evt = [], threading.Lock(), threading.Event()
        self.token = open(os.path.expanduser(cfg['token_file'])).read().strip()
        self.server_ok = False; self.last_report_error = None; self.t0 = time.monotonic()
        self.event('supervisor_start', boot_id=self.boot_id, services=names)

    def find_orphans(self):
        """이전 감독 프로세스가 '다 끝남'을 확인하지 못한 실행을 이번 부팅 기록에서 되살려 조사한다."""
        open_runs, boot = {}, boot_text()
        for r in read_lines(os.path.join(self.log_dir, 'children.jsonl')):
            if r.get('boot') != boot or r.get('service') not in self.by_name:
                continue
            if r.get('clean'):
                open_runs.pop((r['service'], r.get('token')), None)
            else:
                open_runs[(r['service'], r.get('token'))] = (r['pgid'], r['ticks'], r.get('token') or '-')
        for (name, _), track in open_runs.items():
            self.by_name[name].tracks.append(track)
        for s in self.services:
            if not s.tracks:
                continue
            ok, left = s.members()
            if ok and not left:
                s.forget()
            else:
                s.mark_residual('failed' if ok else 'unknown', left)

    def start_block(self, s):
        """새 실행을 막는 이유(없으면 None)."""
        for d in self.services:
            if d.residual:
                return f'{d.name} has {"orphan processes" if d.residual == "failed" else "an unknown process state (orphan check)"}; stop it first'
        ok, procs = scan_processes()
        if not ok:
            return 'process scan unavailable'
        if s.conflicts:
            mine = {tok for d in self.services if d.proc is not None for _, _, tok in d.tracks}
            hit = next((p for p in procs if p['token'] not in mine and any(x.search(p['cmd']) for x in s.conflicts)), None)
            if hit:
                return f"an external process (pid {hit['pid']}) already runs a conflicting node"
        if s.devices:
            h = holders(s.devices)
            if h:
                return f'a device of this service is held by pid {h[0]}'
        return None

    def invalidate_arms(self, why):
        t = time.time()
        append_line(os.path.join(self.log_dir, 'latch.jsonl'), {'t': t, 'reason': why[:120]})
        for s in self.services: s.latch_wall = t
        self.event('arm_invalidated', reason=why[:120])

    def agent_scan(self):
        ok, procs = scan_processes()
        pats = [re.compile(x) for x in self.cfg.get('agent_patterns', AGENT_PATTERNS)]
        tracks = [t for s in self.services if s.name == 'agent' or s.name.startswith('agent-') for t in s.tracks]
        n = sum(1 for p in procs if any(x.search(p['cmd']) for x in pats)
                or any(p['token'] == tok or (p['pgrp'] == pg and p['ticks'] >= tk) for pg, tk, tok in tracks))
        return {'ok': ok, 'present': n}

    def stop_chain(self, s, why):
        """s 와, s 에 묶인(restart_with) 서비스를 멈추고 가장 나쁜 확인 결과를 돌려준다."""
        rank = {'confirmed': 0, 'unknown': 1, 'failed': 2}
        worst = s.stop()
        for d in self.services:
            if s.name in d.restart_with and (d.proc is not None or d.tracks or d.state == 'WAITING'):
                r = self.stop_chain(d, why)
                if r == 'confirmed':
                    d.restarts = []; d.set('WAITING' if d.autostart and not d.requires_arm else 'STOPPED', f'{why}: {s.name}')
                    self.event('service_cascade', service=d.name, because=s.name)
                worst = max(worst, r, key=rank.get)
        return worst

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
                if d.stop() != 'confirmed':
                    self.invalidate_arms(f'stop of {d.name} not confirmed'); continue
                d.restarts = []
                d.set('WAITING' if d.autostart and not d.requires_arm else 'STOPPED', f'{why}: {name} restarted')
                self.event('service_cascade', service=d.name, because=name)
                self.cascade(d.name, why)

    def step(self):
        self.watch_latch()
        now = time.monotonic()
        for s in self.services:
            if s.residual:
                # 남았던 프로세스가 스스로 끝났는지 다시 본다. 사라져도 자동으로 다시 시작하지 않는다.
                ok, left = s.members()
                if ok and not left and s.verify_gone(0.3)[0] == 'confirmed':
                    s.forget(); s.set('FAILED', 'remaining processes exited; manual start required'); self.event('service_residual_cleared', service=s.name)
                continue
            if s.state in ('STOPPED', 'FAILED', 'STOPPING'):
                continue
            if s.proc is not None and s.proc.poll() is not None:            # unexpected exit
                code = s.proc.returncode; s.proc = None; s.last_exit = {'code': code, 't': round(time.time(), 1)}
                gone, left = s.verify_gone(1.0)                      # 주 프로세스만 죽고 하위가 남았는지
                if gone != 'confirmed':
                    s.mark_residual(gone, left); self.event('service_residual', service=s.name, code=code, left=len(left), result=gone)
                    self.invalidate_arms(f'residual processes of {s.name}'); self.cascade(s.name, 'dependency failed')
                    continue
                s.forget()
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
                why = self.start_block(s)
                if why:
                    s.set('STOPPED', f'refused: {why}'[:160]); self.event('service_refused', service=s.name, why=why)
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
            if d is not s and d.group == s.group and (d.proc is not None or d.state not in ('STOPPED', 'FAILED')):
                return d.name
        return None

    def apply(self, a):
        """반환 (성공, 설명, 단계 dict 또는 None)."""
        s = self.by_name.get(a.get('service'))
        if s is None or a.get('action') not in ACTIONS or a['action'] not in s.allowed:
            return False, 'not allowed by the local configuration', None
        act = a['action']
        without_agent = a.get('require_agent_absent') is True
        if without_agent:
            # 서버가 접수한 뒤 여기서 실행하기까지 Agent 가 다시 떴을 수 있다. 실행 직전에 다시 확인한다.
            if act != 'stop' or not s.safe_stop:
                return False, 'refused: only a safe_stop service may be stopped without the Agent', None
            scan = self.agent_scan()
            if not scan['ok'] or scan['present']:
                return False, 'refused: an Agent process is present (or the scan failed) at execution time', None
        if act == 'stop':
            result = self.stop_chain(s, 'dependency stopped')
            s.restarts = []
            if not s.residual: s.set('STOPPED', 'stopped by operator')
            stages = {'process_exit': result, 'motor_stop': 'not_measured', 'mission_cancel': 'not_handled'}
            if without_agent or result != 'confirmed':
                self.invalidate_arms(f'stop of {s.name}: process_exit={result}' + (' without agent' if without_agent else ''))
            if result != 'confirmed':
                return False, f'stop NOT confirmed (process_exit={result}); new starts are blocked', stages
            return True, 'processes exited; motor stop not measured; mission cancel not handled here', stages
        why = self.start_block(s)
        if why: return False, f'refused: {why}', None
        if not s.armed(): return False, 'refused: local arm file for this boot is missing', None
        other = self.group_busy(s)
        if other: return False, f'refused: stop {other} first (group {s.group})', None
        if act == 'restart':
            result = self.stop_chain(s, 'dependency restart')
            if result != 'confirmed':
                self.invalidate_arms(f'restart of {s.name}: process_exit={result}')
                if not s.residual: s.set('STOPPED', 'stopped; restart refused')
                return False, f'restart refused: stop not confirmed ({result})', {'process_exit': result}
            s.restarts = []; s.set('WAITING', 'restart requested'); return True, 'restarting', None
        if s.state not in ('STOPPED', 'FAILED'): return False, f'service is {s.state}', None
        s.restarts = []; s.set('WAITING', f'{act} requested'); return True, 'starting', None

    # ------------------------------------------------------------------ server link
    def report(self):
        self.seq += 1
        body = {'robot_id': self.cfg['robot_id'], 'boot_id': self.boot_id, 'services': [s.view() for s in self.services],
                'ros': self.probe.view(), 'host': {'name': socket.gethostname(), 'uptime_s': round(time.monotonic(), 1)},
                'seq': self.seq, 'agent_scan': self.agent_scan(),
                'action_results': self.results[:16]}
        req = urllib.request.Request(self.cfg['server_url'].rstrip('/') + '/api/v1/agent/supervisor', data=json.dumps(body).encode(), method='POST',
                                     headers={'Authorization': 'Bearer ' + self.token, 'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=3) as r: resp = json.loads(r.read())
            self.results = []
            if not self.server_ok: self.event('server_connected', server_boot=resp.get('server_boot_id'))
            self.server_ok = True; self.last_report_error = None
            for a in resp.get('actions') or []:
                ok, detail, stages = self.apply(a)
                self.results.append(dict({'action_id': a.get('action_id'), 'ok': ok, 'detail': detail}, **({'stages': stages} if stages else {})))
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
        for s in reversed(self.services):                              # reverse start order
            if not s.residual and s.stop() != 'confirmed':
                self.event('service_residual', service=s.name, why='not confirmed at supervisor shutdown')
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
        if s.get('safe_stop') and s.get('group') != 'stack': errs.append(f'{n}: safe_stop is only for a service of group stack')
        for x in s.get('conflicts', []):
            try: re.compile(x)
            except re.error: errs.append(f'{n}: bad conflicts pattern')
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
