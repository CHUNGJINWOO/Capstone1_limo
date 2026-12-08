#!/usr/bin/env python3
"""[Claude-04 · d15 증분] 분산 자동 맵핑 운영 CLI (SSH 터미널용). **실차·실제 Central에서 실행한 적 없다.**

서버의 기존 /api/v1만 부른다. 역할·Lease·지도 허가·게이트 판정·감사 기록은 서버와 게이트가 그대로 담당한다.
게이트 토픽(/d5/operator/request)에 직접 발행하지 않는다.

사용(노트북에서, 서버·중계·Agent가 떠 있는 상태):
  python3 -I integ/field/fleet_cli.py --token-file <0600 admin 토큰 파일> --robot-id limo-01 [--log-dir <폴더>] <명령>
명령:
  status | watch | events | lease            조회
  halt                                       pause → disarm 후 확인
  pause | disarm | mapstop                   정지 방향 요청 하나(Lease 불필요)
  stop                                       서버의 정지 요청(disarm + mapping_stop) 후 확인
  cancel <mission_id> | release              임무 취소 / 본인 Lease 해제
  recover (--robot | --mission <id>) --note "확인한 내용(10자 이상)"
  session [--ttl 60] [--presence 120]        감시 세션. arm·start·resume·goal·save는 이 안에서만

session의 약속: 종료·SIGHUP(SSH 끊김)·입력 끝·입력 없음(--presence 초)·Lease 상실·서버 응답 없음이면
pause → disarm을 보내고 게이트 보고로 확인한 뒤 끝난다.
**막지 못하는 것:** SIGKILL, 노트북 전원 차단·정지, 서버가 Central에 닿지 못하는 경우. 물리 정지 수단을 손에 둔다.

pose graph 저장·복구는 이 도구가 하지 않는다(integ/field/central_map.sh).
종료값: 0 정상 · 1 요청 거부·실패 · 2 사용법·시작 거부 · 3 감시 조건으로 정지 확인 · 4 정지 미확인·결과 불명(물리 정지) · 5 인증 거부
마지막 줄: CLI_RESULT <명령> <OK|REFUSED|USAGE|STOPPED_BY_WATCH|UNCONFIRMED|AUTH> <종료값>
"""
import argparse
import collections
import fcntl
import http.client
import json
import math
import os
import re
import select
import signal
import sys
import threading
import time
import uuid
from pathlib import Path
from urllib import request as urlrequest

# 학습 주석: `python3 -I`는 스크립트 폴더와 사용자 패키지를 경로에 넣지 않는다. 같은 트리의 기존 API 클라이언트만 명시해 넣는다.
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'candidate' / 'fleet_control' / 'rmf_adapter'))
from limo_rmf_adapter.mission_client import TERMINAL, MissionApiError, MissionApiUnavailable, MissionClient  # noqa: E402

SERVER_RE = re.compile(r'http://(127\.0\.0\.1|localhost|\[::1\])(:\d{1,5})?')
NAME_RE = re.compile(r'[A-Za-z0-9_-]{1,64}')
COMMAND_DONE = TERMINAL | {'RECONCILIATION_REQUIRED'}
MAPPING_QUIET = ('IDLE', 'STOPPED', 'PAUSED')        # 게이트가 '탐색이 멈춰 있다'고 보고하는 값. *_REQUESTED·값 없음은 미확인
LEASE_TTL_S, PRESENCE_S = 60.0, 120.0                # [s]
POLL_S, SERVER_LOST_S = 1.0, 5.0                     # 상태 조회 간격, 이만큼 응답이 없으면 정지 절차
HALT_DEADLINE_S, HALT_RESEND_S, HALT_STABLE_S = 40.0, 10.0, 1.0
RESULT_WAIT_S = 45.0
EXIT_OK, EXIT_REFUSED, EXIT_USAGE, EXIT_TRIPPED, EXIT_UNCONFIRMED, EXIT_AUTH = 0, 1, 2, 3, 4, 5
RESULT_NAMES = {0: 'OK', 1: 'REFUSED', 2: 'USAGE', 3: 'STOPPED_BY_WATCH', 4: 'UNCONFIRMED', 5: 'AUTH'}
AUTH_STATUSES = (401, 429)
PHYSICAL = '정지를 확인하지 못했습니다. **물리 정지 수단을 사용하고** 로봇을 눈으로 확인하세요.'


class Journal:
    """요청·거부·감시 사건의 JSONL. 토큰은 요청 본문에 없고 헤더는 기록하지 않는다. 기록 실패가 정지를 막지 않는다."""

    def __init__(self, directory=None):
        self.file = None
        if directory:
            os.makedirs(directory, mode=0o700, exist_ok=True)
            path = os.path.join(directory, 'cli_%s_%d.jsonl' % (time.strftime('%Y%m%d_%H%M%S'), os.getpid()))
            self.path = path
            self.file = os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), 'w', buffering=1)

    def write(self, kind, **data):
        if self.file is None:
            return
        try:
            self.file.write(json.dumps(dict(data, ts=round(time.time(), 3), kind=kind), ensure_ascii=False) + '\n')
        except (OSError, ValueError, TypeError):
            pass


class Printer:
    """화면 출력은 별도 스레드가 한다.

    학습 주석: SSH가 멈추면 터미널 쓰기가 끝나지 않을 수 있다. 주 루프가 print에서 멈추면 정지 절차도 시작하지 못하므로,
    주 루프는 큐에 넣기만 하고 실패는 dead 표시로 알린다."""

    def __init__(self, fd=1):
        self.fd, self.dead = fd, False
        self.queue = collections.deque(maxlen=500)
        self.wake = threading.Event()
        self.busy = False
        threading.Thread(target=self._run, daemon=True).start()

    def __call__(self, text):
        self.queue.append(text)
        self.wake.set()

    def _run(self):
        while True:
            self.wake.wait(0.5)
            self.wake.clear()
            while self.queue:
                self.busy = True
                data = (self.queue.popleft() + '\n').encode('utf-8', 'replace')
                try:
                    while data:
                        data = data[os.write(self.fd, data):]
                except OSError:
                    self.dead = True
                    return
                finally:
                    self.busy = False

    def drain(self, timeout=2.0):
        end = time.monotonic() + timeout
        while (self.queue or self.busy) and not self.dead and time.monotonic() < end:
            time.sleep(0.02)


class Api(MissionClient):
    """기존 MissionClient(토큰 파일 권한 검사·Lease·임무·취소)에 분산 운영 요청만 더한다."""

    def __init__(self, base_url, token_file, journal=None, timeout=4.0):
        super().__init__(base_url, token_file, timeout)
        self.journal = journal or Journal()

    def _req(self, method, path, body=None):
        try:
            status, data = super()._req(method, path, body)
        except MissionApiError as e:
            self.journal.write('refused', method=method, path=path, body=body, status=e.status, code=e.code)
            raise
        except (MissionApiUnavailable, OSError, http.client.HTTPException) as e:
            self.journal.write('unavailable', method=method, path=path, body=body, error=type(e).__name__)
            raise MissionApiUnavailable(str(e) if isinstance(e, MissionApiUnavailable) else type(e).__name__) from None
        if method != 'GET':
            self.journal.write('request', method=method, path=path, body=body, status=status,
                               command_id=data.get('command_id') if isinstance(data, dict) else None)
        return status, data

    def op(self, robot_id, op, **extra):
        return self._req('POST', f'/robots/{robot_id}/distributed-op', dict({'op': op}, **extra))[1]

    def op_view(self, robot_id, command_id):
        return self._req('GET', f'/robots/{robot_id}/distributed-op/{command_id}')[1]

    def stop_request(self, robot_id, request_id):
        return self._req('POST', f'/robots/{robot_id}/stop-request', {'request_id': request_id})[1]

    def stop_view(self, robot_id, request_id):
        return self._req('GET', f'/robots/{robot_id}/stop-request/{request_id}')[1]

    def recover(self, note, robot_id=None, mission_id=None):
        path = f'/missions/{mission_id}/recover' if mission_id else f'/robots/{robot_id}/recover'
        return self._req('POST', path, {'note': note})[1]

    def events(self, limit=30):
        return self._req('GET', f'/events?limit={int(limit)}')[1]['events']


# ---------------------------------------------------------------- 상태 해석
def gate_of(view):
    return ((view or {}).get('distributed') or {}).get('goal_gate') or {}


def report_fresh(view):
    """서버가 '지금의 Central 보고'라고 판정한 경우만 참. 오래된 보고의 armed=False는 증거가 아니다."""
    return bool(view and view.get('online') and (view.get('distributed') or {}).get('central') == 'ONLINE')


def quiet(view):
    """승인 해제 · 탐색 정지 · 활성 목표 없음이 지금 보고로 모두 확인될 때만 참. 모르면 거짓."""
    gate = gate_of(view)
    return report_fresh(view) and gate.get('armed') is False and gate.get('mapping') in MAPPING_QUIET and not gate.get('active')


def summary(view):
    d = (view or {}).get('distributed') or {}
    gate, profile = gate_of(view), d.get('safety_profile') or {}
    lease = (view or {}).get('lease')
    bad = ['%s=%s' % (k, v) for k, v in (profile.get('evidence') or {}).items() if v != 'OK']
    lines = ['로봇 %s · Central %s · Edge %s%s' % ('ONLINE' if view.get('online') else 'OFFLINE', d.get('central'), d.get('edge'),
                                                 '' if report_fresh(view) else '  [게이트 보고가 오래됨: 아래 게이트 값은 현재가 아님]'),
             '게이트 armed=%s · mapping=%s · state=%s · 활성 목표=%s' % (gate.get('armed'), gate.get('mapping'), gate.get('state'),
                                                                bool(gate.get('active'))),
             '프로파일 %s · 지도 %s/%s · SLAM %s · 위치 %s' % (profile.get('profile'), d.get('map_id'), d.get('map_version'),
                                                      d.get('slam'), d.get('localization')),
             '센서 ' + ' · '.join('%s %s' % (k, v.get('status')) for k, v in (d.get('sensors') or {}).items()),
             'Lease ' + ('%s epoch %s' % (lease['owner'], lease['epoch']) if lease else '없음')]
    revoking = (d.get('operating_authority') or {}).get('revoking')
    if revoking:
        lines.append('운영 권한 상실로 서버가 정지 요청 중(%s) — 게이트 확인 전에는 arm·시작이 거부됩니다' % revoking.get('reason'))
    if bad:
        lines.append('안전 증거 차단: ' + ', '.join(bad))
    reasons = [r for r in d.get('block_reasons') or []]
    if reasons:
        lines.append('차단 사유: ' + ', '.join(reasons[:8]))
    for key in ('last_reject', 'last_invalidation'):
        if gate.get(key):
            lines.append('게이트 %s: %s' % (key, gate[key]))
    return lines


def change_key(view):
    """남은 시간처럼 계속 변하는 값을 뺀, 화면에 다시 알릴 만한 상태."""
    d = (view or {}).get('distributed') or {}
    gate = gate_of(view)
    return (view.get('online'), d.get('central'), d.get('edge'), gate.get('armed'), gate.get('mapping'), gate.get('state'),
            bool(gate.get('active')), gate.get('last_reject'), gate.get('last_invalidation'), tuple(d.get('block_reasons') or []),
            tuple((k, v.get('status')) for k, v in (d.get('sensors') or {}).items()),
            ((d.get('operating_authority') or {}).get('revoking') or {}).get('reason'))


def refusal(e):
    return '거부 %s %s' % (e.status, e.code) + (' — %s' % str(e).split(': ', 1)[-1] if ': ' in str(e) else '')


# ---------------------------------------------------------------- 정지(pause → disarm)
def halt(api, robot_id, out, journal, clock=time.monotonic, sleep=time.sleep):
    """pause → disarm을 보내고 게이트 보고로 확인한다. 반환: True 확인 / False 미확인.

    학습 주석: HTTP 202는 '접수'일 뿐 정지가 아니다. 확인 조건은 disarm 명령 SUCCEEDED **그리고** 지금의 게이트 보고에서
    armed=False·맵핑 정지·활성 목표 없음이 HALT_STABLE_S 동안 유지되는 것이다. 두 요청은 Lease 없이도 받는 정지 방향이다.
    pause를 먼저 보내되 결과를 기다리지 않고 바로 disarm을 보낸다(disarm이 늦어지지 않게)."""
    start = clock()
    sent = {'mapping_pause': None, 'disarm': None}        # op -> (command_id, 보낸 시각)
    status, view, stable, said = None, None, None, set()
    out('정지 절차: pause → disarm')
    while True:
        now = clock()
        for op in ('mapping_pause', 'disarm'):
            gate = gate_of(view)
            if sent[op] is None:
                due = True
            elif op == 'disarm':
                age = now - sent[op][1]
                failed = status in COMMAND_DONE and status != 'SUCCEEDED'
                rearmed = status == 'SUCCEEDED' and report_fresh(view) and gate.get('armed') is True
                due = ((failed or rearmed) and age >= 2.0) or (status != 'SUCCEEDED' and age >= HALT_RESEND_S)
            else:                                          # pause를 반복하면 게이트의 정지 확인 창이 다시 시작되므로 필요할 때만
                due = now - sent[op][1] >= HALT_RESEND_S and gate.get('mapping') in (None, 'RUNNING')
            if not due:
                continue
            try:
                sent[op] = (api.op(robot_id, op)['command_id'], now)
                if op == 'disarm':
                    status, stable = None, None
                out('  %s 접수' % op)
            except MissionApiError as e:
                if e.status in AUTH_STATUSES or e.status in (403, 404):
                    out('  %s %s — 재시도하지 않습니다' % (op, refusal(e)))
                    journal.write('halt', result='UNCONFIRMED', reason=e.code)
                    out(PHYSICAL)
                    return False
                if (op, e.code) not in said:
                    said.add((op, e.code))
                    out('  %s %s (다시 시도)' % (op, refusal(e)))
            except MissionApiUnavailable as e:
                if (op, 'unavailable') not in said:
                    said.add((op, 'unavailable'))
                    out('  %s 서버 응답 없음 (다시 시도)' % op)
        try:
            view = api.get_robot(robot_id)
            if sent['disarm']:
                status = api.op_view(robot_id, sent['disarm'][0])['status']
        except (MissionApiError, MissionApiUnavailable):
            view = None
        if status == 'SUCCEEDED' and quiet(view):
            stable = now if stable is None else stable
            if now - stable >= HALT_STABLE_S:
                gate = gate_of(view)
                out('정지 확인(게이트 보고): armed=False · mapping=%s · 활성 목표 없음 (%.1f s)' % (gate.get('mapping'), now - start))
                journal.write('halt', result='CONFIRMED', mapping=gate.get('mapping'))
                return True
        else:
            stable = None
        if now - start >= HALT_DEADLINE_S:
            gate = gate_of(view)
            out('마지막 값: disarm=%s armed=%s mapping=%s' % (status, gate.get('armed'), gate.get('mapping')))
            journal.write('halt', result='UNCONFIRMED', disarm=status, armed=gate.get('armed'), mapping=gate.get('mapping'))
            out(PHYSICAL)
            return False
        sleep(0.5)


# ---------------------------------------------------------------- 감시 세션
class Session:
    HELP = ('명령: arm · disarm · start · pause · resume · mapstop · stop(서버 정지 요청) · save 이름 [층ID [구역ID]]\n'
            '      goal X Y [YAW도] · cancel [임무ID] · status · events · quit · help · 빈 줄(Enter)=운영자 확인\n'
            '로봇을 움직일 수 있는 명령(arm·start·resume·goal)은 다음 줄에 y를 입력해야 보낸다.')
    MOVING = ('arm', 'start', 'resume', 'goal')

    def __init__(self, api, robot_id, out, journal=None, ttl=LEASE_TTL_S, presence=PRESENCE_S, clock=time.monotonic, sleep=time.sleep):
        self.api, self.robot_id, self.out = api, robot_id, out
        self.journal = journal or Journal()
        self.ttl, self.presence, self.clock, self.sleep = ttl, presence, clock, sleep
        self.reason = None                 # 정지 절차를 시작하게 한 사유(처음 것만)
        self.opened = False                # 이 세션이 이동을 여는 요청을 하나라도 보냈는가
        self.lease = self.view = None
        self.me = ''
        self.confirm = None                # y를 기다리는 (이름, 실행 함수)
        self.commands = []                 # [(이름, command_id, 보낸 시각)]
        self.missions = {}                 # mission_id -> 마지막 상태
        self.stops = []                    # [request_id]
        self.last_key = None
        now = clock()
        self.last_input = self.last_poll_ok = self.last_renew_ok = now
        self.next_poll = self.next_renew = now
        self.warned = False

    def trigger(self, reason):
        if self.reason is None:
            self.reason = reason

    # ---- 시작 ----
    def start(self):
        """반환: None이면 시작, 아니면 종료값."""
        me = self.api.get_me()
        if me.get('role') != 'admin':
            self.out('admin 토큰이 필요합니다(현재 역할: %s)' % me.get('role'))
            return EXIT_USAGE
        self.me = me['name']
        view = self.api.get_robot(self.robot_id)
        if not view.get('distributed') or not view['distributed'].get('goal_gate_connected'):
            self.out('서버가 Central 게이트 구성이 아닙니다(--central-goal-gate)')
            return EXIT_USAGE
        # 같은 계정의 Lease가 살아 있으면 획득은 갱신이 되어 앞 승인이 이어진다. 해제 후 획득해 새 세대를 만든다
        # (서버의 Lease 상실 정지가 있으면 앞 승인은 폐기된다). 새 세션이 앞 세션의 승인·맵핑을 물려받지 않게 한다.
        old = self.api.get_lease(self.robot_id)
        if old and old.get('owner') == self.me:
            self.api.lease(self.robot_id, 'release')
        self.lease = self.api.lease(self.robot_id, 'acquire', self.ttl, 'fleet_cli session')
        self.last_renew_ok = self.clock()
        self.next_renew = self.last_renew_ok + self.ttl / 4
        view = self.api.get_robot(self.robot_id)
        for line in summary(view):
            self.out(line)
        gate = gate_of(view)
        if report_fresh(view) and (gate.get('armed') is True or gate.get('mapping') not in MAPPING_QUIET or gate.get('active')):
            self.out('감시 없이 남아 있는 승인·맵핑·목표가 있습니다. 먼저 정지합니다.')
            self.journal.write('trip', reason='LEFTOVER_STATE')
            if not halt(self.api, self.robot_id, self.out, self.journal, self.clock, self.sleep):
                return EXIT_UNCONFIRMED
        self.last_input = self.last_poll_ok = self.clock()
        self.out('감시 세션 시작: Lease epoch %s (TTL %g s, 자동 갱신). %g s 동안 입력이 없으면 정지합니다.' % (self.lease['epoch'], self.ttl, self.presence))
        self.out(self.HELP)
        return None

    # ---- 주기 작업 ----
    def tick(self):
        now = self.clock()
        if getattr(self.out, 'dead', False):
            self.trigger('OUTPUT_LOST')
        left = self.presence - (now - self.last_input)
        if left <= 0:
            self.trigger('PRESENCE_TIMEOUT')
        elif left <= self.presence / 4 and not self.warned:
            self.warned = True
            self.out('\a운영자 확인 필요: %d s 안에 Enter를 누르세요. 없으면 pause → disarm 후 종료합니다.' % math.ceil(left))
        if self.reason:
            return
        try:
            if now >= self.next_renew:
                self._renew(now)
            if now >= self.next_poll and not self.reason:
                self.next_poll = now + POLL_S
                self._poll()
        except MissionApiError as e:
            if e.status in AUTH_STATUSES:
                self.out('인증 거부: ' + refusal(e))
                self.trigger('AUTH_REFUSED')
            else:
                self.out('조회·갱신 ' + refusal(e))
        except MissionApiUnavailable:
            pass                                            # 아래의 경과 시간으로 판정한다
        now = self.clock()
        if now - self.last_poll_ok > SERVER_LOST_S:
            self.trigger('SERVER_UNREACHABLE')
        if now - self.last_renew_ok > self.ttl * 0.75:
            self.trigger('LEASE_RENEW_FAILED')

    def _renew(self, now):
        try:
            lease = self.api.lease(self.robot_id, 'renew', self.ttl)
        except MissionApiError as e:
            if e.status == 409:
                self.trigger('LEASE_LOST:' + e.code)
                return
            raise
        except MissionApiUnavailable:
            self.next_renew = now + 1.0
            raise
        if lease.get('epoch') != self.lease['epoch']:
            self.trigger('LEASE_LOST:EPOCH_CHANGED')
        self.last_renew_ok = now
        self.next_renew = now + self.ttl / 4

    def _poll(self):
        view = self.api.get_robot(self.robot_id)
        self.view, self.last_poll_ok = view, self.clock()
        lease = view.get('lease')
        if not lease or lease.get('owner') != self.me or lease.get('epoch') != self.lease['epoch']:
            self.trigger('LEASE_LOST')
            return
        key = change_key(view)
        if key != self.last_key:
            self.last_key = key
            for line in summary(view):
                self.out('· ' + line)
        for item in list(self.commands):
            name, command_id, since = item
            result = self.api.op_view(self.robot_id, command_id)
            if result['status'] in COMMAND_DONE:
                self.commands.remove(item)
                self.out('%s → %s %s' % (name, result['status'], result.get('detail') or ''))
                self.journal.write('result', op=name, command_id=command_id, status=result['status'], detail=result.get('detail'))
            elif self.clock() - since > RESULT_WAIT_S:
                self.commands.remove(item)
                self.out('%s → 결과 불명(%s). 다시 보내지 말고 status로 확인하세요.' % (name, result['status']))
        for mission_id, last in list(self.missions.items()):
            mission = self.api.get_mission(mission_id)
            if mission['status'] != last:
                self.missions[mission_id] = mission['status']
                self.out('임무 %s → %s %s' % (mission_id, mission['status'], mission.get('detail') or ''))
            if mission['status'] in TERMINAL:
                del self.missions[mission_id]
        for request_id in list(self.stops):
            state = self.api.stop_view(self.robot_id, request_id)['state']
            if state != 'REQUESTED':
                self.stops.remove(request_id)
                self.out('정지 요청 → ' + ('게이트 정지 확인' if state == 'STOP_CONFIRMED' else PHYSICAL))
                self.journal.write('result', op='stop', status=state)

    # ---- 입력 ----
    def handle(self, line):
        self.last_input, self.warned = self.clock(), False
        words = line.split()
        if self.confirm is not None:
            name, run = self.confirm
            self.confirm = None
            if words == ['y']:
                self._send(name, run)
                return
            self.out('%s 취소(y가 아님)' % name)               # 다른 명령을 쳤으면 아래에서 그대로 처리한다(정지가 막히지 않게)
        if not words or self.reason:
            return
        name, args = words[0], words[1:]
        if name == 'quit':
            self.trigger('QUIT')
        elif name == 'help':
            self.out(self.HELP)
        elif name == 'status':
            self._read(lambda: [self.out(x) for x in summary(self.api.get_robot(self.robot_id))])
        elif name == 'events':
            self._read(lambda: print_events(self.api, self.out, 15))
        elif name in ('disarm', 'pause', 'mapstop'):
            op = {'disarm': 'disarm', 'pause': 'mapping_pause', 'mapstop': 'mapping_stop'}[name]
            self._send(name, lambda: self._op(name, op, lease=False))
        elif name == 'stop':
            self._send(name, self._stop)
        elif name == 'cancel':
            self._send(name, lambda: self._cancel(args[0] if args else None))
        elif name == 'save':
            if not 1 <= len(args) <= 3 or not NAME_RE.fullmatch(args[0]):
                self.out('사용: save 이름(영문·숫자·_-) [층ID [구역ID]]')
                return
            extra = dict(zip(('name', 'floor_id', 'area_id'), args))
            self._send(name, lambda: self._op(name, 'save', **extra))
        elif name in ('arm', 'start', 'resume') and not args:
            op = {'arm': 'arm', 'start': 'mapping_start', 'resume': 'mapping_resume'}[name]
            self._ask(name, lambda: self._op(name, op))
        elif name == 'goal':
            try:
                x, y = float(args[0]), float(args[1])
                yaw = math.radians(float(args[2])) if len(args) == 3 else 0.0
                if len(args) not in (2, 3) or not all(math.isfinite(v) for v in (x, y, yaw)):
                    raise ValueError
            except (ValueError, IndexError):
                self.out('사용: goal X Y [YAW도]  (map 좌표 [m])')
                return
            self._ask(name, lambda: self._goal(x, y, yaw))
        else:
            self.out('모르는 명령: %s (help)' % name)

    def _ask(self, name, run):
        self.confirm = (name, run)
        self.out("'%s'는 로봇 이동을 허용·시작할 수 있습니다. 보내려면 y:" % name)

    def _read(self, run):
        try:
            run()
        except MissionApiError as e:
            self.out(refusal(e))
        except MissionApiUnavailable:
            self.out('서버 응답 없음')

    def _send(self, name, run):
        if self.reason:                                      # 정지 사유가 생긴 뒤에는 아무것도 더 보내지 않는다
            return
        if name in self.MOVING:
            self.opened = True                               # 응답을 못 받아도 열렸을 수 있다 → 종료 때 반드시 정지
        try:
            run()
        except MissionApiError as e:
            self.out('%s %s' % (name, refusal(e)))
            if e.status in AUTH_STATUSES:
                self.trigger('AUTH_REFUSED')
        except MissionApiUnavailable:
            self.out('%s: 응답 없음 — 결과 불명. 다시 보내지 말고 status로 확인하세요.' % name)

    def _op(self, label, op, lease=True, **extra):
        if lease:
            extra['lease_epoch'] = self.lease['epoch']
        command_id = self.api.op(self.robot_id, op, **extra)['command_id']
        self.commands.append((label, command_id, self.clock()))
        self.out('%s 접수(%s). 접수는 완료가 아닙니다.' % (label, command_id))

    def _goal(self, x, y, yaw):
        d = self.api.get_robot(self.robot_id).get('distributed') or {}
        mission, _ = self.api.create_mission(self.robot_id, {'frame_id': 'map', 'x': x, 'y': y, 'yaw_rad': yaw}, 'cli-' + uuid.uuid4().hex,
                                             'fleet_cli', lease_id=self.lease['lease_id'], lease_epoch=self.lease['epoch'],
                                             map_id=d.get('map_id'), map_version=d.get('map_version'))
        self.missions[mission['mission_id']] = mission['status']
        self.out('임무 %s %s' % (mission['mission_id'], mission['status']))

    def _cancel(self, mission_id):
        ids = [mission_id] if mission_id else [m['mission_id'] for m in self.api.list_missions(self.robot_id) if m['status'] not in TERMINAL]
        if not ids:
            self.out('취소할 진행 임무가 없습니다')
        for one in ids:
            view = self.api.cancel_mission(one, 'cli-' + uuid.uuid4().hex)
            self.missions[one] = view['status']
            self.out('임무 %s 취소 요청 → %s (취소 완료 확인 전)' % (one, view['status']))

    def _stop(self):
        request_id = 'cli-' + uuid.uuid4().hex
        self.api.stop_request(self.robot_id, request_id)
        self.stops.append(request_id)
        self.out('정지 요청 접수(맵핑 STOP — 이어서 하려면 pause를 쓰세요). 확인 전입니다.')

    # ---- 종료 ----
    def finish(self):
        reason = self.reason or 'QUIT'
        self.journal.write('trip', reason=reason, opened=self.opened)
        self.out('세션 종료 사유: ' + reason)
        try:
            view = self.api.get_robot(self.robot_id)
        except (MissionApiError, MissionApiUnavailable):
            view = None
        # 아무것도 열지 않았고 지금 조용한 상태가 확인될 때만 정지 요청을 생략한다. 모르면 보낸다.
        if not self.opened and quiet(view):
            self.out('보낸 이동 요청이 없고 게이트가 정지 상태입니다.')
        elif not halt(self.api, self.robot_id, self.out, self.journal, self.clock, self.sleep):
            self.out('Lease는 해제하지 않고 만료되게 둡니다.')
            return EXIT_AUTH if reason == 'AUTH_REFUSED' else EXIT_UNCONFIRMED
        try:
            lease = self.api.get_lease(self.robot_id)
            # admin은 남의 Lease도 해제할 수 있으므로, 이 세션의 것일 때만 해제한다.
            if lease and self.lease and lease.get('owner') == self.me and lease.get('epoch') == self.lease['epoch']:
                self.api.lease(self.robot_id, 'release')
                self.out('Lease 해제')
        except (MissionApiError, MissionApiUnavailable):
            self.out('Lease 해제를 확인하지 못했습니다(만료되면 풀립니다)')
        return EXIT_OK if reason == 'QUIT' else EXIT_AUTH if reason == 'AUTH_REFUSED' else EXIT_TRIPPED

    def run(self, fd=0):
        code = self.start()
        if code is not None:
            return code
        buffer = b''
        try:
            while not self.reason:
                try:
                    ready = select.select([fd], [], [], 0.25)[0]
                    if ready:
                        data = os.read(fd, 4096)
                        if not data:
                            self.trigger('INPUT_EOF')
                        buffer += data
                        while b'\n' in buffer and not self.reason:
                            line, buffer = buffer.split(b'\n', 1)
                            self.handle(line.decode('utf-8', 'replace'))
                except OSError:
                    self.trigger('INPUT_ERROR')
                if not self.reason:
                    self.tick()
        except Exception as e:                                # noqa: BLE001 — 도구의 결함도 정지 절차를 거친다
            self.trigger('INTERNAL_ERROR:%s' % type(e).__name__)
        return self.finish()


# ---------------------------------------------------------------- 단일 명령
def print_events(api, out, limit):
    for e in reversed(api.events(limit)):
        out('%s %-8s %s %s' % (time.strftime('%H:%M:%S', time.localtime(e['ts'])), e['level'], e['kind'], e['message']))


def wait_command(api, robot_id, command_id, out, clock=time.monotonic, sleep=time.sleep):
    end = clock() + RESULT_WAIT_S
    while clock() < end:
        result = api.op_view(robot_id, command_id)
        if result['status'] in COMMAND_DONE:
            out('%s %s' % (result['status'], result.get('detail') or ''))
            return EXIT_OK if result['status'] == 'SUCCEEDED' else EXIT_REFUSED
        sleep(0.5)
    out('결과 불명. status로 확인하세요.')
    return EXIT_UNCONFIRMED


def one_shot(a, api, out, journal):
    rid = a.robot_id
    if a.command == 'status':
        view = api.get_robot(rid)
        if a.json:                                  # 순서 스크립트용: 서버의 로봇 보기 그대로(비밀 값 없음) + 정지 판정
            out(json.dumps({'quiet': quiet(view), 'report_fresh': report_fresh(view), 'robot': view}, ensure_ascii=False))
            return EXIT_OK
        for line in summary(view):
            out(line)
        for m in api.list_missions(rid, 10):
            if m['status'] not in TERMINAL:
                out('진행 임무 %s %s %s' % (m['mission_id'], m['status'], m.get('detail') or ''))
    elif a.command == 'watch':
        last = None
        while True:
            view = api.get_robot(rid)
            if change_key(view) != last:
                last = change_key(view)
                out(time.strftime('--- %H:%M:%S'))
                for line in summary(view):
                    out(line)
            if getattr(out, 'dead', False):
                return EXIT_OK
            time.sleep(a.interval)
    elif a.command == 'events':
        print_events(api, out, a.limit)
    elif a.command == 'lease':
        out(json.dumps(api.get_lease(rid), ensure_ascii=False))
    elif a.command == 'release':
        lease = api.get_lease(rid)
        if lease and lease.get('owner') != api.get_me().get('name'):
            out('다른 계정(%s)의 Lease는 해제하지 않습니다' % lease.get('owner'))
            return EXIT_REFUSED
        out(json.dumps(api.lease(rid, 'release'), ensure_ascii=False))
    elif a.command == 'halt':
        return EXIT_OK if halt(api, rid, out, journal) else EXIT_UNCONFIRMED
    elif a.command in ('pause', 'disarm', 'mapstop'):
        op = {'pause': 'mapping_pause', 'disarm': 'disarm', 'mapstop': 'mapping_stop'}[a.command]
        return wait_command(api, rid, api.op(rid, op)['command_id'], out)
    elif a.command == 'stop':
        request_id = 'cli-' + uuid.uuid4().hex
        state = api.stop_request(rid, request_id)['state']
        end = time.monotonic() + RESULT_WAIT_S
        while state == 'REQUESTED' and time.monotonic() < end:
            time.sleep(0.5)
            state = api.stop_view(rid, request_id)['state']
        out('게이트 정지 확인' if state == 'STOP_CONFIRMED' else '%s: %s' % (state, PHYSICAL))
        return EXIT_OK if state == 'STOP_CONFIRMED' else EXIT_UNCONFIRMED
    elif a.command == 'cancel':
        view = api.cancel_mission(a.mission_id, 'cli-' + uuid.uuid4().hex)
        out('취소 요청 → %s (취소 완료 확인 전이면 status로 확인)' % view['status'])
    elif a.command == 'recover':
        # 복구는 막힌 상태를 푸는 요청이다. 서버가 증거를 다시 검사하며, 사람의 확인 없이 보내지 않는다.
        if not a.yes:
            out('로봇이 실제로 멈춰 있고 앞 이동의 결과를 확인했습니까? 보내려면 y:')
            getattr(out, 'drain', lambda: None)()
            if sys.stdin.readline().strip() != 'y':
                out('취소')
                return EXIT_REFUSED
        api.recover(a.note, robot_id=None if a.mission else rid, mission_id=a.mission)
        out('복구 요청이 받아들여졌습니다. status로 확인하세요.')
    return EXIT_OK


def parser():
    ap = argparse.ArgumentParser(prog='fleet_cli', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--server', default='http://127.0.0.1:18480', help='노트북 loopback 주소만')
    ap.add_argument('--token-file', required=True, help='0600 토큰 파일 경로(내용은 출력·기록하지 않는다)')
    ap.add_argument('--robot-id', required=True)
    ap.add_argument('--log-dir', help='요청·결과 JSONL을 남길 폴더(권장)')
    sub = ap.add_subparsers(dest='command', required=True)
    sub.add_parser('status').add_argument('--json', action='store_true')
    for name in ('lease', 'release', 'halt', 'pause', 'disarm', 'mapstop', 'stop'):
        sub.add_parser(name)
    sub.add_parser('watch').add_argument('--interval', type=float, default=1.0)
    sub.add_parser('events').add_argument('--limit', type=int, default=30)
    sub.add_parser('cancel').add_argument('mission_id')
    r = sub.add_parser('recover')
    group = r.add_mutually_exclusive_group(required=True)
    group.add_argument('--robot', action='store_true')
    group.add_argument('--mission')
    r.add_argument('--note', required=True)
    r.add_argument('--yes', action='store_true')
    s = sub.add_parser('session')
    s.add_argument('--ttl', type=float, default=LEASE_TTL_S, help='Lease TTL 20..120 s')
    s.add_argument('--presence', type=float, default=PRESENCE_S, help='입력이 없으면 정지하는 시간 30..600 s')
    return ap


def main(argv=None):
    ap = parser()
    a = ap.parse_args(argv)
    if not SERVER_RE.fullmatch(a.server):
        ap.error('--server는 http://127.0.0.1:<포트> 형태만(토큰을 다른 기기로 보내지 않는다)')
    if not re.fullmatch(r'[A-Za-z0-9_.-]{1,64}', a.robot_id):
        ap.error('bad --robot-id')
    if a.command in ('cancel',) and not re.fullmatch(r'm_[a-f0-9]{12}', a.mission_id):
        ap.error('bad mission id')
    if a.command == 'session' and not (20 <= a.ttl <= 120 and 30 <= a.presence <= 600):
        ap.error('--ttl 20..120, --presence 30..600')
    # 환경의 HTTP 프록시를 거치면 loopback 요청과 토큰이 밖으로 나갈 수 있다. 이 프로세스에서는 프록시를 쓰지 않는다.
    urlrequest.install_opener(urlrequest.build_opener(urlrequest.ProxyHandler({})))
    out = Printer()
    try:
        journal = Journal(a.log_dir)
        api = Api(a.server, a.token_file, journal)
    except (OSError, PermissionError) as e:
        out('시작 거부: %s' % e)
        out.drain()
        return EXIT_USAGE
    code, lock = EXIT_USAGE, None
    try:
        if a.command == 'session':
            runtime = os.environ.get('XDG_RUNTIME_DIR') or '/tmp'
            # 같은 로봇의 감시 세션은 하나만. 둘이면 한쪽의 Lease 해제가 다른 쪽에 영향을 준다.
            lock = open(os.path.join(runtime, 'fleet_cli_%d_%s.lock' % (os.getuid(), a.robot_id)), 'a')
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                out('이 로봇의 감시 세션이 이미 있습니다')
                return EXIT_USAGE
            session = Session(api, a.robot_id, out, journal, a.ttl, a.presence)
            # SIGHUP=SSH·터미널 끊김, SIGTSTP=Ctrl-Z(멈추면 감시가 죽으므로 정지 사유로 바꾼다). 두 번째 신호는 정지 절차를 끊지 못한다.
            for name in ('SIGINT', 'SIGTERM', 'SIGHUP', 'SIGQUIT', 'SIGTSTP'):
                signal.signal(getattr(signal, name), lambda *_, n=name: session.trigger('SIGNAL:' + n))
            for name in ('SIGTTIN', 'SIGTTOU'):
                signal.signal(getattr(signal, name), signal.SIG_IGN)
            code = session.run(0)
        else:
            if a.command == 'halt':
                for name in ('SIGINT', 'SIGTERM', 'SIGHUP', 'SIGQUIT'):
                    signal.signal(getattr(signal, name), signal.SIG_IGN)
            code = one_shot(a, api, out, journal)
    except MissionApiError as e:
        out(refusal(e))
        code = EXIT_AUTH if e.status in AUTH_STATUSES else EXIT_REFUSED
    except MissionApiUnavailable as e:
        out('서버 응답 없음(%s). 결과를 알 수 없습니다.' % e)
        code = EXIT_UNCONFIRMED
    except KeyboardInterrupt:
        code = EXIT_OK
    finally:
        # 마지막 줄은 스크립트가 읽는 고정 형식이다: CLI_RESULT <명령> <이름> <종료값>
        out('CLI_RESULT %s %s %d' % (a.command, RESULT_NAMES.get(code, 'UNKNOWN'), code))
        out.drain()
    return code


if __name__ == '__main__':
    sys.exit(main())
