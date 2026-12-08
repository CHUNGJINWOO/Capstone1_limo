"""[D16 · B1] 운영 권한(Lease)을 잃은 주행 승인의 폐기. 분산 구성(`--central-goal-gate`)에서만 동작한다. 웹과 SSH/CLI에 같은 규칙.

학습 주석: 게이트의 arm은 Lease를 모른다. 그래서 Lease가 사라져도 자동 맵핑(Frontier)은 계속 달릴 수 있었다. 이 모듈은 이동을 여는
요청(arm·맵핑 시작·재개)을 받을 때 그 요청의 **운영 권한**(Lease 소유자·epoch·서버 부팅·Agent 부팅·Central 세션)을 기록하고,
그 가운데 하나라도 달라지면 정지 방향 요청(disarm, 필요하면 mapping_pause)과 임무 취소만 보낸다.

  - 보낼 수 있는 것은 멈추는 요청뿐이다. 승인·해제·재개를 자동으로 하지 않는다.
  - 게이트 보고로 승인 해제·맵핑 정지가 확인될 때까지 '폐기 중'으로 남겨 새 arm·시작·임무를 막는다(모르면 차단).
  - 확인 뒤에도 아무것도 자동으로 다시 켜지 않는다. 새 운영자는 arm부터 다시 해야 한다.
  - 서버가 요청을 전달하지 못하는 장애(서버·Agent 종료, 통신 단절)는 LIMO의 Watchdog·Edge Gate가 별도로 막는다(이 모듈의 범위 밖).
판정 근거는 서버가 가진 Lease 표와 Agent가 전달한 게이트 보고다. 읽기 전용(viewer) 접속의 종료는 Lease가 없으므로 영향이 없다.
"""
import json
import time
import uuid

from .distributed import runtime_view

# 이 값이면 '탐색이 멈춰 있다'. PAUSE_REQUESTED·STOP_REQUESTED·RUNNING·값 없음은 정지 미확인.
QUIET_MAPPING = ('IDLE', 'STOPPED', 'PAUSED')
OPENING_OPS = ('arm', 'mapping_start', 'mapping_resume')
COMMAND_DONE = ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED', 'EXPIRED', 'RECONCILIATION_REQUIRED')
RESEND_MIN_S = 2.0        # 앞 요청의 결과가 나온 뒤에도 승인이 남아 있으면 이 간격 이상을 두고 다시 보낸다
REVOKE_PENDING = 'DRIVE_AUTHORITY_REVOKE_PENDING'
# 구성요소 재시작: 진행 중 임무의 결과는 알 수 없으므로 '취소됨'으로 만들지 않고 기존의 세션 변경 처리(결과 불명)에 맡긴다.
RESTART_REASONS = ('SERVER_RESTARTED', 'AGENT_RESTARTED', 'AGENT_RECONNECTED', 'CENTRAL_SESSION_CHANGED', 'EDGE_RESTARTED')


class DriveAuthorityMixin:
    # ------------------------------------------------------------ 저장(meta 표: 서버 재시작 뒤에도 남는다)
    def _authority_get(self, key, robot_id):
        row = self.db.one('SELECT v FROM meta WHERE k=?', (key + robot_id,))
        if not row:
            return None
        try:
            value = json.loads(row['v'])
            return value if isinstance(value, dict) else {'invalid': True}
        except ValueError:
            return {'invalid': True}               # 읽을 수 없는 기록은 '권한 확인 불가'로 다룬다

    def _authority_put(self, key, robot_id, value):
        self.db.x('INSERT OR REPLACE INTO meta(k,v) VALUES(?,?)', (key + robot_id, json.dumps(value)))

    def _authority_del(self, key, robot_id):
        self.db.x('DELETE FROM meta WHERE k=?', (key + robot_id,))

    def drive_binding(self, robot_id):
        return self._authority_get('drive_authority:', robot_id)

    def drive_revocation(self, robot_id):
        return self._authority_get('drive_revoke:', robot_id)

    # ------------------------------------------------------------ [D17] Lease의 시스템 세대 (틈 0 무효화, 사용자 결정 11-30)
    # 학습 주석: Lease는 서버만 안다. 그래서 '획득할 때 서버가 본 세대'(서버·Agent 부팅, Central 세션, Edge 부팅, 시계 감시
    # 세션·복구 시도 횟수)를 Lease에 찍어 둔다. 하나라도 달라지면 그 Lease를 해제하고, 같은 값만 arm에 실어 보낸다.
    # 서버가 변화를 늦게 알아도, 게이트와 central_net이 **이 도장**을 자기 현재 값과 대조하므로 옛 Lease로는 열리지 않는다.
    def reported_clock(self, robot_id):
        """Agent가 전달한 시계 복구 상태. None=전달 없음(기능 없음 또는 알 수 없음). 형식이 틀리면 enabled=True·값 없음(차단)."""
        r = self.robots.get(robot_id) or {}
        central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
        clock = central.get('clock_authority')
        if clock is None:
            return None
        if not isinstance(clock, dict) or type(clock.get('enabled')) is not bool:
            return {'enabled': True, 'session': None, 'attempts': None, 'state': None}
        if clock['enabled'] is False:
            return {'enabled': False, 'session': None, 'attempts': None, 'state': None}
        session, attempts, state = clock.get('session'), clock.get('attempts'), clock.get('state')
        return {'enabled': True,
                'session': session if isinstance(session, str) and 0 < len(session) <= 64 else None,
                'attempts': attempts if type(attempts) is int and 0 <= attempts <= 10 ** 9 else None,
                'state': state if isinstance(state, str) and len(state) <= 32 else None}

    def lease_acquire_block(self, robot_id):
        """시계 복구가 진행 중이라는 지금 보고가 있으면 새 Lease를 내주지 않는다(세대가 바뀌는 중의 도장을 만들지 않는다)."""
        if not self.gate_enabled():
            return None
        report = self._generation_now(robot_id)['report']
        clock = report and report['clock']
        return 'CLOCK_RECOVERY_IN_PROGRESS' if clock and clock['enabled'] and clock['state'] != 'IDLE' else None

    def _generation_now(self, robot_id):
        """지금 확인되는 세대. report=None이면 Central·Edge 보고가 지금 것이 아니다."""
        r = self.robots.get(robot_id) or {}
        now = {'server_boot': self.boot_id, 'agent_boot': (r.get('agent') or {}).get('boot_id'), 'report': None}
        if r:
            view = runtime_view(r)
            if view['central'] == 'ONLINE' and view['edge'] == 'ONLINE' and view['central_session'] and view['edge_boot']:
                now['report'] = {'central_session': view['central_session'], 'edge_boot': view['edge_boot'],
                                 'clock': self.reported_clock(robot_id)}
        return now

    def stamp_lease(self, robot_id, lease_epoch):
        """새 Lease 세대가 생길 때 한 번. 같은 소유자의 갱신은 다시 찍지 않는다."""
        now = self._generation_now(robot_id)
        record = {'epoch': lease_epoch, 'server_boot': now['server_boot'], 'agent_boot': now['agent_boot'], 'complete': False,
                  'central_session': None, 'edge_boot': None, 'clock': None}
        if now['report']:
            clock = now['report']['clock']
            if not (clock and clock['enabled'] and (clock['session'] is None or clock['attempts'] is None)):
                record.update(complete=True, central_session=now['report']['central_session'], edge_boot=now['report']['edge_boot'],
                              clock=clock)
        self._authority_put('lease_generation:', robot_id, record)

    def _generation_change(self, robot_id, record, now):
        """확인된 세대 변화의 사유(없으면 None). 모르는 값은 '변화'로 치지 않는다(차단은 generation_block이 한다)."""
        if record.get('server_boot') != now['server_boot']:
            return 'SERVER_RESTARTED'
        if record.get('agent_boot') != now['agent_boot']:
            return 'AGENT_RESTARTED'
        report = now['report']
        if not report or not record.get('complete'):
            return None
        if record.get('central_session') != report['central_session']:
            return 'CENTRAL_SESSION_CHANGED'
        if record.get('edge_boot') != report['edge_boot']:
            return 'EDGE_RESTARTED'
        old, new = record.get('clock'), report['clock']
        if new and new['enabled']:
            if not old or not old.get('enabled'):
                return 'CLOCK_GENERATION_APPEARED'          # 찍을 때 없던 시계 세대가 생겼다(앞 Lease의 대상이 아니다)
            if new['attempts'] is not None and new['attempts'] != old.get('attempts'):
                return 'CLOCK_RECOVERY'
            if new['session'] is not None and new['session'] != old.get('session'):
                return 'CLOCK_SESSION_CHANGED'
        return None

    def check_lease_generation(self, robot_id):
        lease = self.lease_view(robot_id)
        record = self._authority_get('lease_generation:', robot_id)
        if not lease or not record or record.get('invalid') or record.get('epoch') != lease['epoch']:
            return
        now = self._generation_now(robot_id)
        reason = self._generation_change(robot_id, record, now)
        if reason is None:
            report = now['report']
            # 보고 전에 얻은 Lease: 시계 세대가 없는 실행에서만 첫 보고를 받아들인다. 시계 복구가 켜진 실행에서는 다시 획득해야 한다.
            if report and not record.get('complete') and not (report['clock'] and report['clock']['enabled']):
                self._authority_put('lease_generation:', robot_id, dict(record, complete=True,
                    central_session=report['central_session'], edge_boot=report['edge_boot'], clock=report['clock']))
            return
        with self.lock, self.state_transaction():
            self.manual_benches.pop(robot_id, None)
            self.db.x('DELETE FROM locks WHERE robot_id=?', (robot_id,))
            self.db.event('lease_released', f'system generation changed ({reason}): lease of {lease["owner"]!r} discarded', robot_id,
                          level='warning', data={'reason': reason, 'lease_epoch': lease['epoch'],
                                                 'clock': (now['report'] or {}).get('clock')})
            _, gate, _ = self._authority_gate(robot_id)
            if self.drive_binding(robot_id) is not None or gate.get('armed') is True or gate.get('mapping') == 'RUNNING':
                self.revoke_drive_authority(robot_id, reason)

    def generation_block(self, robot_id):
        """지금의 Lease로 이동을 열 수 없는 세대 사유(Lease가 없거나 문제없으면 None). 모르면 차단."""
        lease = self.lease_view(robot_id)
        if not lease:
            return None
        record = self._authority_get('lease_generation:', robot_id)
        if not record or record.get('invalid') or record.get('epoch') != lease['epoch']:
            return 'LEASE_GENERATION_UNKNOWN'
        now = self._generation_now(robot_id)
        if self._generation_change(robot_id, record, now):
            return 'LEASE_GENERATION_CHANGED'
        report = now['report']
        if not report:
            return None if not (record.get('clock') or {}).get('enabled') else 'CLOCK_RECOVERY_STATE_UNKNOWN'
        clock, stamped = report['clock'], record.get('clock')
        if stamped and stamped.get('enabled') and (not clock or not clock['enabled']):
            return 'CLOCK_RECOVERY_STATE_UNKNOWN'
        if clock and clock['enabled']:
            if not record.get('complete'):
                return 'LEASE_GENERATION_UNKNOWN'
            if clock['session'] is None or clock['attempts'] is None:
                return 'CLOCK_RECOVERY_STATE_UNKNOWN'
            if clock['state'] != 'IDLE':
                return 'CLOCK_RECOVERY_IN_PROGRESS'
        return None

    def gate_authority_problem(self, robot_id):
        """시계 복구가 켜진 실행에서 게이트가 도장 대조를 지원한다고 보고하지 않으면 arm을 열지 않는다(None=문제 없음).

        학습 주석: 대조하지 않는 게이트에 arm을 보내면 서버가 변화를 늦게 아는 동안 옛 권한이 통과한다. 모르면 닫는다."""
        clock = self.reported_clock(robot_id)
        if not clock or not clock['enabled']:
            return None
        _, gate, _ = self._authority_gate(robot_id)
        api = gate.get('clock_authority_api')
        return None if type(api) is int and api == 1 else 'GATE_CLOCK_AUTHORITY_UNAVAILABLE'

    def arm_authority(self, robot_id, lease):
        """arm에 싣는 도장(시계 복구가 켜진 실행만). 게이트와 central_net이 자기 현재 값과 대조한다. 값은 Lease를 찍을 때의 것."""
        record = self._authority_get('lease_generation:', robot_id) or {}
        clock = record.get('clock') or {}
        if record.get('epoch') != lease['epoch'] or not clock.get('enabled'):
            return None
        return {'clock_session': clock.get('session'), 'attempts': clock.get('attempts'),
                'server_boot': record.get('server_boot'), 'lease_epoch': lease['epoch']}

    def drive_authority_view(self, robot_id):
        """화면·CLI 표시용(권한을 새로 주지 않는다)."""
        binding, revoke = self.drive_binding(robot_id), self.drive_revocation(robot_id)
        delegated = self.delegation(robot_id)
        return {'delegated': None if not delegated else {'owner': delegated['owner'], 'assigned_by': delegated['assigned_by']},
                'holder': None if not binding else {'owner': binding.get('owner'), 'lease_epoch': binding.get('epoch')},
                'revoking': None if not revoke else {'reason': revoke.get('reason'), 'since': revoke.get('at')}}

    # ------------------------------------------------------------ 관리자가 RMF에 지정한 Lease (사용자 결정 A, 11-30)
    # 학습 주석: RMF는 Lease를 스스로 얻지도 arm하지도 못한다. 관리자가 RMF에 **지정한 그 Lease 세대**에 한해, **지정한 관리자**가
    # arm할 수 있다. 앞 Lease의 승인은 넘어오지 않으며(위의 폐기 규칙), RMF Lease를 잃으면 이 승인도 폐기된다.
    def record_delegation(self, robot_id, lease_epoch, owner, assigned_by):
        old = self._authority_get('delegated_lease:', robot_id)
        if old and old.get('epoch') == lease_epoch:
            return                                 # 같은 세대의 갱신. 다른 관리자의 갱신이 지정자를 바꾸지 않는다
        self._authority_put('delegated_lease:', robot_id, {'epoch': lease_epoch, 'owner': owner, 'assigned_by': assigned_by})

    def delegation(self, robot_id):
        """지금의 Lease가 관리자가 지정한 것일 때만 그 기록(아니면 None)."""
        record, lease = self._authority_get('delegated_lease:', robot_id), self.lease_view(robot_id)
        if not record or not lease or (record.get('epoch'), record.get('owner')) != (lease['epoch'], lease['owner']):
            return None
        return record if record.get('assigned_by') and record['assigned_by'] != lease['owner'] else None

    def delegated_arm_allowed(self, robot_id, requester):
        record = self.delegation(robot_id)
        return bool(record and record['assigned_by'] == requester)

    # ------------------------------------------------------------ 권한 기록
    def bind_drive_authority(self, robot_id, lease, command_id, central_session):
        """이동을 여는 요청을 접수할 때 부른다(호출자가 Lease 소유·epoch를 이미 확인, 같은 트랜잭션)."""
        new = {'owner': lease['owner'], 'epoch': lease['epoch'], 'server_boot': self.boot_id,
               'agent_boot': ((self.robots.get(robot_id) or {}).get('agent') or {}).get('boot_id'),
               'central_session': central_session}
        old = self.drive_binding(robot_id)
        commands = old.get('commands', []) if old and all(old.get(k) == v for k, v in new.items()) else []
        self._authority_put('drive_authority:', robot_id, dict(new, commands=(commands + [command_id])[-20:], at=time.time()))

    # ------------------------------------------------------------ 판정
    def _authority_gate(self, robot_id):
        """(지금의 Central 보고인가, 게이트 보고, 보고 시각)."""
        r = self.robots.get(robot_id)
        if not r or runtime_view(r)['central'] != 'ONLINE':
            return False, {}, None
        central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
        gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
        return True, gate, r.get('state_ts')

    def _authority_loss(self, robot_id, binding):
        """결속한 권한이 더는 유효하지 않은 사유(없으면 None). 장애 종류를 사건 기록에서 구분하기 위한 코드다."""
        if binding.get('invalid'):
            return 'AUTHORITY_RECORD_INVALID'
        if binding.get('server_boot') != self.boot_id:
            return 'SERVER_RESTARTED'
        r = self.robots.get(robot_id) or {}
        if (r.get('agent') or {}).get('boot_id') != binding.get('agent_boot'):
            return 'AGENT_SESSION_CHANGED'
        lease = self.lease_view(robot_id)
        if lease is None:
            # 해제는 행을 지우고, 만료는 행이 남는다.
            return 'LEASE_EXPIRED' if self.db.one('SELECT 1 AS x FROM locks WHERE robot_id=?', (robot_id,)) else 'LEASE_RELEASED'
        if (lease['owner'], lease['epoch']) != (binding.get('owner'), binding.get('epoch')):
            return 'LEASE_REPLACED'
        session = runtime_view(r).get('central_session') if r else None
        if session and session != binding.get('central_session'):
            return 'CENTRAL_SESSION_CHANGED'
        return None

    def check_drive_authority(self, robot_id):
        """상태 보고·주기 작업마다 부른다."""
        if not self.gate_enabled() or robot_id not in self.robots:
            return
        self.check_lease_generation(robot_id)             # [D17] 재시작·시계 복구 전의 Lease는 여기서 해제된다
        if self.drive_revocation(robot_id) is not None:
            self._progress_revocation(robot_id)
            return
        binding = self.drive_binding(robot_id)
        if binding is not None:
            reason = self._authority_loss(robot_id, binding)
        else:
            # 기록 없이 승인·탐색이 켜져 있는데 운영자(Lease)가 아무도 없다.
            fresh, gate, _ = self._authority_gate(robot_id)
            moving = fresh and (gate.get('armed') is True or gate.get('mapping') == 'RUNNING')
            reason = 'NO_OPERATING_LEASE' if moving and self.lease_view(robot_id) is None else None
        if reason:
            self.revoke_drive_authority(robot_id, reason)

    def on_new_lease(self, robot_id):
        """새 세대의 Lease가 발급됐다. 앞의 승인·탐색은 새 운영자에게 넘어가지 않는다."""
        if not self.gate_enabled() or self.drive_revocation(robot_id) is not None:
            return
        fresh, gate, _ = self._authority_gate(robot_id)
        if self.drive_binding(robot_id) is not None:
            self.revoke_drive_authority(robot_id, 'LEASE_REPLACED')
        elif fresh and (gate.get('armed') is True or gate.get('mapping') == 'RUNNING'):
            self.revoke_drive_authority(robot_id, 'NEW_LEASE_DOES_NOT_INHERIT')

    def on_agent_reconnected(self, robot_id):
        if self.gate_enabled() and self.drive_binding(robot_id) is not None:
            self.revoke_drive_authority(robot_id, 'AGENT_RECONNECTED')

    def on_robot_unreachable(self, robot_id):
        if self.gate_enabled() and self.drive_binding(robot_id) is not None:
            self.revoke_drive_authority(robot_id, 'ROBOT_COMMUNICATION_LOST')

    # ------------------------------------------------------------ 폐기
    def _already_stopped(self, robot_id, binding):
        """보낼 것이 없는 상태(운영자가 이미 정지·해제): 여는 요청이 모두 끝났고, 그 결과보다 **새로운** 게이트 보고가 정지 상태."""
        if not binding or binding.get('invalid') or self.pending_distributed_ops(robot_id) & set(OPENING_OPS):
            return False
        fresh, gate, ts = self._authority_gate(robot_id)
        if not fresh or gate.get('armed') is not False or gate.get('mapping') not in QUIET_MAPPING or gate.get('active'):
            return False
        for command_id in binding.get('commands', []):
            c = self.db.one('SELECT status,acked_at FROM commands WHERE command_id=?', (command_id,))
            if not c or c['status'] not in COMMAND_DONE or not c['acked_at'] or not ts or ts <= c['acked_at']:
                return False
        return True

    def revoke_drive_authority(self, robot_id, reason):
        from .service import MISSION_TERMINAL
        with self.lock, self.state_transaction():
            if self.drive_revocation(robot_id) is not None:
                return
            binding = self.drive_binding(robot_id)
            self._authority_del('drive_authority:', robot_id)
            if self._already_stopped(robot_id, binding):
                self.db.event('drive_authority_released', 'operating authority ended while already stopped (%s)' % reason, robot_id)
                return
            self._authority_put('drive_revoke:', robot_id, {'reason': reason, 'at': time.time(), 'commands': [],
                                                            'owner': (binding or {}).get('owner'), 'epoch': (binding or {}).get('epoch')})
            self.db.event('drive_authority_revoked', 'operating authority lost (%s): drive approval discarded, stop requested' % reason,
                          robot_id, level='warning', data={'reason': reason, 'owner': (binding or {}).get('owner'),
                                                           'lease_epoch': (binding or {}).get('epoch')})
            for m in self.db.q('SELECT mission_id,status,cancel_requested FROM missions WHERE robot_id=?', (robot_id,)):
                if reason not in RESTART_REASONS and m['status'] not in MISSION_TERMINAL and not m['cancel_requested'] and m['status'] != 'RECONCILIATION_REQUIRED':
                    self.cancel_mission(m['mission_id'], 'authority-revoked')
        self._progress_revocation(robot_id)

    def _progress_revocation(self, robot_id):
        record = self.drive_revocation(robot_id)
        if record is None:
            return
        fresh, gate, ts = self._authority_gate(robot_id)
        if not fresh:
            return                                 # 전달할 수 없다. 폐기 중으로 남아 새 요청을 막는다
        sent = [dict(c) for c in (self.db.one('SELECT command_id,status,acked_at,created_at,payload_json FROM commands WHERE command_id=?', (i,))
                                  for i in record.get('commands', [])) if c]
        for c in sent:
            c['op'] = json.loads(c['payload_json'])['op']
        disarms = [c for c in sent if c['op'] == 'disarm']
        quiet = gate.get('armed') is False and gate.get('mapping') in QUIET_MAPPING and not gate.get('active')
        # 확인: disarm이 성공으로 끝났고, 그 뒤에 온 게이트 보고가 승인 해제·탐색 정지·활성 목표 없음.
        if quiet and any(c['status'] == 'SUCCEEDED' and c['acked_at'] and ts and ts > c['acked_at'] for c in disarms):
            with self.lock, self.state_transaction():
                self._authority_del('drive_revoke:', robot_id)
                self.db.event('drive_authority_revoke_confirmed', 'gate reports disarmed, mapping %s (%s)' % (gate.get('mapping'), record['reason']),
                              robot_id, data={'reason': record['reason'], 'seconds': round(time.time() - record['at'], 3)})
            return
        open_ops = self.pending_distributed_ops(robot_id)
        last = disarms[-1] if disarms else None
        wanted = []
        if 'disarm' not in open_ops and (last is None or (time.time() - last['created_at'] >= RESEND_MIN_S and
                                                         (last['status'] != 'SUCCEEDED' or gate.get('armed') is True))):
            wanted.append('disarm')
        pauses = [c for c in sent if c['op'] == 'mapping_pause']
        if gate.get('mapping') == 'RUNNING' and 'mapping_pause' not in open_ops \
                and (not pauses or time.time() - pauses[-1]['created_at'] >= RESEND_MIN_S):
            wanted.append('mapping_pause')
        if not wanted:
            return
        view = runtime_view(self.robots[robot_id])
        with self.lock, self.state_transaction():
            record = self.drive_revocation(robot_id)
            if record is None:
                return
            now = time.time()
            for op in wanted:
                cid = 'c_' + uuid.uuid4().hex[:12]
                payload = {'op': op, 'name': '', 'central_session': view['central_session'], 'map_id': view['map_id'],
                           'operator': 'server:authority', 'lease_epoch': None}
                self.db.x('INSERT INTO commands(command_id,robot_id,mission_id,type,payload_json,status,seq,created_at,expires_at) '
                          'VALUES(?,?,?,?,?,?,?,?,?)', (cid, robot_id, None, 'distributed_op', json.dumps(payload), 'PENDING',
                                                       self.db.next_seq('cmd_seq'), now, now + 10.0))
                record['commands'] = (record.get('commands', []) + [cid])[-20:]
            self._authority_put('drive_revoke:', robot_id, record)
