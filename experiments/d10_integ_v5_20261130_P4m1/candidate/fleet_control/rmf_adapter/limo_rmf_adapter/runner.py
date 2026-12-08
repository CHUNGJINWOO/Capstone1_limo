"""MissionRunner: executes a sequence of Nav2 goals for ONE robot exclusively through the Mission Manager API.

Policies (all enforced here, independent of Open-RMF so they can be tested without it):
 * single active mission per robot: at most one mission of ours is in flight; the next goal is submitted only after the previous one is terminal;
 * ownership: a non-terminal mission of another principal (e.g. the web UI) or a RECONCILIATION_REQUIRED mission blocks submissions (no queueing behind it);
 * stale commands: every path carries a generation; results/progress of older generations are dropped, and an older generation's goals are never submitted;
 * duplicate goals: stable idempotency key rmf:<robot>:<boot>:<gen>:<idx>; an ambiguous create is recorded and is never resent;
 * cancel: finished only when the Mission Manager reports a terminal status (CANCELED/SUCCEEDED/FAILED...), never on the request being accepted;
 * cancel requests: one request per mission and attempt number (stable request_id, kept on disk). A new attempt is made only when the server
   says the earlier one is unconfirmed AND allows an automatic retry, at most CANCEL_ATTEMPTS_MAX times. Only a request that did not
   reach the server is repeated (same id, backoff);
 * connection loss: link state OFFLINE, nothing is assumed; after reconnect previous missions are reconciled or canceled;
 * map binding (distributed): the nav graph belongs to ONE map. Goals are sent only while the Central map id/version equals the configured one
   and, if configured, the server's identity hash of the uploaded Central grid equals it too.
"""
import json, os, threading, time, uuid
from .mission_client import MissionApiError, MissionApiUnavailable, TERMINAL

LINK_OK, LINK_OFFLINE, LINK_ROBOT_OFFLINE, LINK_RECONCILE, LINK_FOREIGN, LINK_ORPHAN, LINK_NO_LEASE = 'OK', 'SERVER_UNREACHABLE', 'ROBOT_OFFLINE', 'RECONCILIATION_REQUIRED', 'FOREIGN_MISSION_ACTIVE', 'ORPHAN_MISSION_CANCELING', 'NO_CONTROL_LEASE'
LINK_MAP_UNCONFIGURED, LINK_MAP_MISMATCH = 'MAP_BINDING_UNCONFIGURED', 'MAP_BINDING_MISMATCH'
CANCEL_ATTEMPTS_MAX = 3                 # 한 임무에 이 어댑터가 새로 요청하는 취소 시도의 상한
CANCEL_BACKOFF_MAX_S = 10.0             # 서버에 닿지 않은 취소 요청의 재전송 간격 상한


class MissionRunner:
    def __init__(self, client, robot_id, state_path, log=print, poll_s=0.5, comm_fail_threshold=2, submit_timeout_s=60.0, queue_timeout_s=45.0, boot_id=None, use_lease=True, lease_ttl_s=20.0, expected_map=None, expected_identity_sha256=None):
        self.c, self.robot_id, self.state_path, self.log = client, robot_id, state_path, log
        self.poll_s, self.comm_fail_threshold, self.submit_timeout_s, self.queue_timeout_s = poll_s, comm_fail_threshold, submit_timeout_s, queue_timeout_s
        self.boot_id = boot_id or uuid.uuid4().hex[:8]
        # nav graph가 만들어진 지도 (map_id, map_version). 형식이 틀리면 설정이 없는 것으로 본다(분산에서는 차단).
        ok_map = isinstance(expected_map, (tuple, list)) and len(expected_map) == 2 and all(isinstance(v, str) and v for v in expected_map)
        self.expected_map = tuple(expected_map) if ok_map else None
        # 선택 항목: 격자의 크기·해상도·원점·좌표계·칸 내용 해시. 설정했는데 형식이 틀리면 지도 설정 전체를 없는 것으로 본다.
        self.expected_identity = expected_identity_sha256
        if expected_identity_sha256 is not None and not (isinstance(expected_identity_sha256, str) and len(expected_identity_sha256) == 64
                                                         and all(c in '0123456789abcdef' for c in expected_identity_sha256)):
            self.expected_map = None
        self.lease_deadline = 0.0
        self.lease_reason = 'delegated lease unavailable'
        self.lease_epoch = None
        self.lock = threading.RLock(); self.stop_evt = threading.Event(); self.thread = None
        self.me = None
        self.binding = None
        self.lease_id = None
        self.uncertain_key = None
        self.state_error = False                      # our principal name, learned from created missions' created_by
        self.link = LINK_OFFLINE; self.comm_fails = 0; self.robot = None; self.last_error = ''
        self.gen = 0                        # current path generation
        self.goals = []; self.idx = 0; self.cb = None   # pending/active path: goals[(x,y,yaw)], next index, callbacks object
        self.active = None                  # {'mission_id','key','gen','idx','created','cancel_sent','status'}
        self.cancel_wanted = False; self.foreign_reason = None; self._foreign_t = 0.0; self.orphans = set(); self.events = []
        self.cancel_book = {}               # mission_id → {'n': 시도 번호, 'sent': 서버가 받았는가, 'fails': 전송 실패 수}
        self.cancel_next = {}               # mission_id → 이 단조 시각 전에는 다시 보내지 않는다(저장하지 않음)
        self._load_state()

    # ---------- persistence (only ids; no secrets)
    def _load_state(self):
        try:
            with open(self.state_path) as f: s = json.load(f)
            if s.get('robot_id') != self.robot_id:
                raise ValueError('state belongs to another robot')
            self.orphans.update(s.get('orphan_ids', []))
            self.uncertain_key = s.get('uncertain_key')
            self.cancel_book = {str(k): {'n': int(v['n']), 'sent': v['sent'] is True, 'fails': 0}
                                for k, v in (s.get('cancel_book') or {}).items()}
            if s.get('mission_id'): self.orphans.add(s['mission_id']); self._ev('adopt', f"previous run left mission {s['mission_id']}: it will be canceled before any new path")
        except FileNotFoundError: pass
        except Exception as e: self.state_error = True; self.last_error = f'state file unreadable: {type(e).__name__}'; self._ev('state_error', self.last_error)

    def _save_state(self):
        tmp = self.state_path + '.tmp'
        with open(tmp, 'w') as f: json.dump({'mission_id': self.active['mission_id'] if self.active else None, 'robot_id': self.robot_id, 'orphan_ids': sorted(self.orphans), 'uncertain_key': self.uncertain_key, 'cancel_book': self.cancel_book, 'boot_id': self.boot_id, 't': time.time()}, f)
        os.replace(tmp, self.state_path)

    def _ev(self, kind, msg):
        self.events.append((time.time(), kind, msg)); del self.events[:-200]; self.log(f'[runner {self.robot_id}] {kind}: {msg}')

    # ---------- public API (called from RMF threads)
    def start(self):
        self.thread = threading.Thread(target=self._loop, daemon=True, name='mission-runner'); self.thread.start()

    def close(self):
        self.stop_evt.set(); self.thread and self.thread.join(3)
    def follow_path(self, goals, cb):
        """goals: list of (x, y, yaw) in the Nav2 map frame; cb has progress(gen, idx, remaining_s), done(gen, ok, reason). Replaces the previous path."""
        with self.lock:
            self.gen += 1; g = self.gen
            if self.link != LINK_OK or self.uncertain_key or self.state_error or not self.lease_ok():
                cb.done(g, False, 'control unavailable')
                return g
            self.goals, self.idx, self.cb = list(goals), 0, cb
            if self._cancellable(): self.cancel_wanted = True
            self._ev('path', f'generation {g}: {len(goals)} goals' + ('; previous mission is being canceled first' if self.cancel_wanted else ''))
            return g

    def stop(self):
        with self.lock:
            self.gen += 1; self.goals, self.idx = [], 0
            if self._cancellable(): self.cancel_wanted = True; self._ev('stop', 'RMF asked to stop: canceling the active mission')

    def snapshot(self):
        with self.lock:
            return {'link': self.link, 'robot': self.robot, 'gen': self.gen, 'active': dict(self.active) if self.active else None, 'pending_goals': max(0, len(self.goals) - self.idx),
                    'cancel_pending': self.cancel_wanted, 'orphans': sorted(self.orphans), 'last_error': self.last_error}

    def busy_foreign(self):
        """True when another owner's mission (or a reconciliation-required one) is active: RMF tasks must not be accepted then."""
        with self.lock: return bool(self.foreign_reason)

    def lease_ok(self):
        """Fenced by a LOCAL deadline (monotonic): if the lease cannot be renewed in time we stop acting even though the server is unreachable."""
        return self.lease_id is not None and time.monotonic() < self.lease_deadline

    def _invalidate_path(self, reason):
        # 이전 경로의 결과나 후속 waypoint를 새 연결 세대로 가져가지 않는다.
        with self.lock:
            if self.goals:
                gen, cb = self.gen, self.cb
                self.gen += 1
                self.goals, self.idx, self.cb = [], 0, None
                if cb:
                    cb.done(gen, False, reason)
            if self._cancellable():
                self.cancel_wanted = True

    def _manage_lease(self):
        # RMF는 관리자가 위임한 Lease를 읽는다. 조회 시각부터 RTT까지
        # 유효기간에 포함시켜 네트워크 지연으로 권한이 길어지지 않게 한다.
        before = time.monotonic()
        prior = (self.lease_id, self.lease_epoch)
        previous_expired = prior[0] is not None and not self.lease_ok()
        ok, lease = self._comm(self.c.get_lease, self.robot_id)
        lease = lease if ok and lease else {}
        epoch = lease.get('epoch')
        remaining = lease.get('remaining_s')
        valid = (lease.get('owner') == self.me and type(epoch) is int and epoch > 0
                 and lease.get('lease_id') == f'lease_{epoch}'
                 and type(remaining) in (float, int) and 0.2 < remaining <= 300
                 and before + remaining - 0.2 > time.monotonic())
        self.lease_id, self.lease_epoch = (lease['lease_id'], epoch) if valid else (None, None)
        self.lease_deadline = before + remaining - 0.2 if valid else 0.0
        self.lease_reason = 'held' if valid else 'delegated lease unavailable'
        if previous_expired or (prior[0] and prior != (self.lease_id, self.lease_epoch)):
            self._invalidate_path('control lease lost or replaced')

    def check_available_now(self):
        """Fresh (synchronous) ownership check used when RMF asks for a bid: never rely on a 1 s old cache. Returns (ok, reason)."""
        if self.link != LINK_OK or self.uncertain_key or self.orphans or self.state_error:
            return False, self.link if self.link != LINK_OK else 'mission reconciliation required'
        if not self.lease_ok(): return False, f'no control lease ({self.lease_reason})'
        # [D8] motion_allowed는 진행 중 임무의 연결 판정이다. 새 목표만 막는 안전 증거(예: STALL_PENDING)는 서버가 접수 때
        # 거부하므로, 입찰 단계에서 미리 거절한다. 보고가 없으면 판단하지 않는다(서버·게이트가 최종 거부).
        blocked = ((self.robot or {}).get('distributed') or {}).get('new_goal_block')
        if blocked: return False, f'new goal blocked: {blocked}'
        r = self._foreign_block()
        if r == 'unknown': return False, 'Mission Manager not reachable: cannot verify that the robot is free'
        self.foreign_reason = r
        return (r is None), r

    def busy(self):
        with self.lock: return bool(self.goals) or (self.active is not None and not self._terminal(self.active)) or bool(self.orphans)

    def _cancellable(self):
        # 취소는 정지 방향 요청이라 결과가 불확실한 임무에도 보낼 수 있다. 반복 여부는 _request_cancel이 제한한다.
        return bool(self.active) and not self._terminal(self.active)

    @staticmethod
    def _terminal(a): return a.get('status') in TERMINAL

    # ---------- loop
    def _loop(self):
        while not self.stop_evt.is_set():
            try: self._tick()
            except Exception as e:
                self.last_error = f'internal: {type(e).__name__}: {e}'; self._ev('internal_error', self.last_error)
            self.stop_evt.wait(self.poll_s)

    def _comm(self, fn, *a):
        """Run an API call; returns (ok, value). A connection problem flips the link state; protocol errors are re-raised."""
        try:
            v = fn(*a); self.comm_fails = 0; return True, v
        except MissionApiUnavailable:
            self._invalidate_path('API connection lost')
            self.comm_fails += 1
            if self.link != LINK_OFFLINE:
                self.link = LINK_OFFLINE; self._ev('link', 'Mission Manager unreachable: robot reported OFFLINE to RMF; active mission result is UNKNOWN until reconnect')
            return False, None

    def _tick(self):
        if not self.me:
            ok, who = self._comm(self.c.get_me)
            if not ok: return
            if who.get('role') != 'rmf':
                self.last_error = 'RMF robot-scoped principal required'
                return
            self.me = who.get('name')
            if not self.me:
                return
        ok, robot = self._comm(self.c.get_robot, self.robot_id)
        if not ok: return
        # Fleet 재시작과 Edge·Central 재시작은 독립적인 권한 변경 원인이다.
        runtime = robot.get('distributed') or {}
        agent = robot.get('agent') or {}
        binding = (robot.get('fleet_boot_id'), agent.get('boot_id'),
                   runtime.get('edge_boot'), runtime.get('edge_session'), runtime.get('edge_epoch'),
                   runtime.get('central_session'))
        if self.binding is not None and self.binding != binding:
            self._invalidate_path('Fleet, Edge or Central binding changed')
        self.binding = binding
        with self.lock:
            prev = self.link; self.robot = robot
            if not robot.get('online'): self.link = LINK_ROBOT_OFFLINE
            elif robot.get('reconciliation_required') or not robot.get('reconciled', True): self.link = LINK_RECONCILE
            elif runtime and not runtime.get('motion_allowed'): self.link = LINK_RECONCILE
            elif runtime and self.expected_map is None: self.link = LINK_MAP_UNCONFIGURED
            elif runtime and (runtime.get('map_id'), runtime.get('map_version')) != self.expected_map: self.link = LINK_MAP_MISMATCH
            elif runtime and self.expected_identity and ((runtime.get('central_map') or {}).get('central') or {}).get('identity_sha256') != self.expected_identity: self.link = LINK_MAP_MISMATCH
            else: self.link = LINK_OK
            if self.link != LINK_OK:
                self._invalidate_path(self.link)
            if prev != self.link:
                why = ', '.join(str(x) for x in (runtime.get('block_reasons') or [])[:6]) if runtime and self.link == LINK_RECONCILE else ''
                self._ev('link', f'{prev} -> {self.link}' + (f' (motion blocked: {why})' if why else ''))
        self._manage_lease()
        if not self.lease_ok() and self.link == LINK_OK: self.link = LINK_NO_LEASE
        self._track_active()
        if time.time() - self._foreign_t > 1.0:
            self._foreign_t = time.time(); r = self._foreign_block()
            if r != 'unknown': self.foreign_reason = r
        self._cancel_orphans()
        self._maybe_cancel()
        self._maybe_submit()

    def _track_active(self):
        with self.lock: a = dict(self.active) if self.active else None
        if not a or self._terminal(a): return
        ok, m = self._comm(self.c.get_mission, a['mission_id'])
        if not ok: return
        st = m['status']
        with self.lock:
            if not self.active or self.active['mission_id'] != a['mission_id']: return
            self.active['status'] = st; self.active['detail'] = m.get('detail'); self.active['cancel'] = m.get('cancel')
            if a['gen'] == self.gen and not self.cancel_wanted and st in ('EXECUTING', 'ACCEPTED') and self.cb:
                d = ((m.get('progress') or {}).get('distance_remaining_m'))
                if isinstance(d, (int, float)): self.cb.progress(a['gen'], a['idx'], d)
            if st in TERMINAL: self._finish(m)
            elif st == 'RECONCILIATION_REQUIRED':
                self.last_error = f"mission {a['mission_id']} needs reconciliation by the Mission Manager"; self.foreign_reason = self.last_error
                if a['gen'] == self.gen and self.cb: self.cb.done(a['gen'], False, 'RECONCILIATION_REQUIRED'); self.goals, self.idx, self.cb = [], 0, None   # report once
            elif a['gen'] != self.gen and not self.cancel_wanted: self.cancel_wanted = True

    def _finish(self, m):
        a = self.active; st = m['status']; self._ev('mission', f"{a['mission_id']} {st} ({m.get('detail')})")
        stale = a['gen'] != self.gen
        if not stale and self.cb:
            if st == 'SUCCEEDED':
                self.idx += 1
                if self.idx >= len(self.goals): self.cb.done(a['gen'], True, 'arrived'); self.goals, self.idx = [], 0
            else:
                self.cb.done(a['gen'], False, f'{st}: {m.get("detail")}'); self.goals, self.idx = [], 0
        self.cancel_wanted = False
        self._forget_cancel(a['mission_id'])
        self.active = None; self._save_state()

    def _cancel_orphans(self):
        for mid in sorted(self.orphans):
            ok, m = self._comm(self.c.get_mission, mid)
            if not ok: return
            if m['status'] in TERMINAL: self.orphans.discard(mid); self._forget_cancel(mid); self._ev('orphan', f'{mid} is {m["status"]}'); self._save_state(); continue
            self.link = LINK_ORPHAN if self.link == LINK_OK else self.link
            if m['status'] == 'CANCELING' and not (m.get('cancel') or {}).get('auto_retry_allowed'): continue
            if self._request_cancel(mid, m.get('cancel')) is not None: self._ev('orphan', f'cancel requested for {mid} left by a previous adapter run')

    def _forget_cancel(self, mid):
        self.cancel_book.pop(mid, None); self.cancel_next.pop(mid, None)

    def _request_cancel(self, mid, view):
        """취소 요청을 보낼 차례면 보내고 서버의 임무 표시를 돌려준다. 보낼 것이 없거나 전달하지 못하면 None.

        view는 서버 임무 표시의 'cancel' 항목(없을 수 있음). 서버가 받은 요청은 다시 보내지 않으며, 서버가 앞 시도를 '확인 안 됨'으로
        보고 자동 재시도를 허용할 때만 다음 번호의 시도를 만든다."""
        entry = self.cancel_book.get(mid) or {'n': 1, 'sent': False, 'fails': 0}
        if entry['sent']:
            if not (view or {}).get('auto_retry_allowed') or entry['n'] >= CANCEL_ATTEMPTS_MAX:
                return None
            entry = {'n': entry['n'] + 1, 'sent': False, 'fails': 0}
        self.cancel_book[mid] = entry
        if time.monotonic() < self.cancel_next.get(mid, 0.0):
            return None
        rid = f"rmf-cancel:{self.robot_id}:{mid}:{entry['n']}"
        try:
            ok, m = self._comm(self.c.cancel_mission, mid, rid)
        except MissionApiError as exc:                              # 서버가 거부: 같은 요청을 바로 반복하지 않는다
            self.cancel_next[mid] = time.monotonic() + CANCEL_BACKOFF_MAX_S
            self.last_error = f'cancel of {mid} refused: {exc.code}'; self._ev('cancel_refused', self.last_error)
            return None
        if not ok:                                                  # 도착 여부 불명: 같은 ID로 간격을 늘려 다시 보낸다
            entry['fails'] += 1
            self.cancel_next[mid] = time.monotonic() + min(self.poll_s * 2 ** min(entry['fails'], 8), CANCEL_BACKOFF_MAX_S)
            return None
        entry.update(sent=True, fails=0); self._save_state()
        return m

    def _maybe_cancel(self):
        with self.lock:
            a = self.active
            if not (self.cancel_wanted and a and not self._terminal(a)): return
            mid, view = a['mission_id'], a.get('cancel')
        m = self._request_cancel(mid, view)
        if m is not None:
            with self.lock:
                if self.active and self.active['mission_id'] == mid: self.active['cancel_sent'] = True; self.active['status'] = m['status']; self.active['cancel'] = m.get('cancel')
                self._ev('cancel', f'cancel requested for {mid}; waiting for the robot-side result (now {m["status"]})')
                if m['status'] in TERMINAL: self._finish(m)

    def _foreign_block(self):
        ok, ms = self._comm(self.c.list_missions, self.robot_id)
        if not ok: return 'unknown'
        # 응답을 잃은 POST는 동일 요청 ID의 기존 기록만 조회한다.
        if self.uncertain_key:
            for mission in ms:
                if (mission.get('idempotency_key') == self.uncertain_key
                        and mission.get('created_by') == self.me):
                    self.orphans.add(mission['mission_id'])
                    self.uncertain_key = None
                    self._save_state()
                    break
        mine = {self.active['mission_id']} if self.active else set()
        for m in ms:
            if m['status'] in TERMINAL: continue
            if m['status'] == 'RECONCILIATION_REQUIRED': return f"mission {m['mission_id']} requires reconciliation"
            if m['mission_id'] in self.orphans or m['mission_id'] in mine: continue
            return f"mission {m['mission_id']} ({m['status']}) owned by {m.get('created_by')!r} is active"
        return None

    def _maybe_submit(self):
        with self.lock:
            if self.active or self.orphans or self.uncertain_key or self.state_error or self.cancel_wanted or not self.goals or self.link != LINK_OK or not self.lease_ok(): return
            gen, idx = self.gen, self.idx; x, y, yaw = self.goals[idx]
        why = self._foreign_block()
        if why == 'unknown': return
        with self.lock:
            if why:
                if self.link == LINK_OK: self.link = LINK_FOREIGN
                if self.last_error != why: self._ev('blocked', why + ': RMF path is not submitted (no queueing behind another owner)')
                self.last_error = why; return
            if gen != self.gen or not self.lease_ok():
                return
            key = f'rmf:{self.robot_id}:{self.boot_id}:{gen}:{idx}'
            lease_id, epoch = self.lease_id, self.lease_epoch
            runtime = (self.robot or {}).get('distributed') or {}
            self.uncertain_key = key
            # 먼저 디스크에 남겨 전송 직후 프로세스가 종료되어도 이전 요청을 다시 보내지 않는다.
            self._save_state()
        try:
            m, created = self.c.create_mission(
                self.robot_id, {'frame_id': 'map', 'x': x, 'y': y, 'yaw_rad': yaw},
                key, f'source=rmf gen={gen} wp={idx}', lease_id=lease_id, lease_epoch=epoch,
                # 분산에서는 설정한 지도를 보낸다. 확인과 전송 사이에 Central 지도가 바뀌면 서버가 거부한다.
                map_id=self.expected_map[0] if runtime else None, map_version=self.expected_map[1] if runtime else None)
        except MissionApiError as exc:
            with self.lock:
                if 400 <= exc.status < 500:
                    self.uncertain_key = None
                    self._save_state()
                self._invalidate_path(exc.code)
            return
        except MissionApiUnavailable:
            self.link = LINK_OFFLINE
            self._invalidate_path('mission receipt unknown')
            return
        with self.lock:
            self.uncertain_key = None
            self.active = {'mission_id': m['mission_id'], 'key': key, 'gen': gen, 'idx': idx, 'status': m['status'], 'created': created, 'cancel_sent': False, 'detail': m.get('detail'), 't': time.time()}
            self._save_state(); self._ev('submit', f"{m['mission_id']} -> ({x:.2f},{y:.2f}) key={key} created={created}")
            if gen != self.gen: self.cancel_wanted = True
