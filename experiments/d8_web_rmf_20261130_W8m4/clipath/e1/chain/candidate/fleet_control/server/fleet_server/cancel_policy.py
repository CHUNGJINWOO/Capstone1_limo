"""분산 구성의 취소·재전송·불확실(UNKNOWN) 정책. `--central-goal-gate`를 켠 경우에만 쓰며, 호출자가 Fleet 잠금·트랜잭션을 쥔다.

배경(학습용 요약)
- "취소 접수"는 "로봇이 멈췄다"가 아니다. 종료는 Agent가 게이트 결과로 올린 ACK 또는 증거가 있는 운영자 복구로만 확정한다.
- 취소는 정지 방향 요청이라 막지 않는 쪽이 안전하지만, 같은 요청을 주기마다 새 명령으로 만들면 기록이 폭증하고 상태가 흔들린다.
  그래서 "결과를 기다리는 취소가 있으면 새로 만들지 않기 + 요청 ID 멱등 + 자동 호출자는 횟수 제한 + 간격 제한"을 둔다.
  사람(운영자)의 재시도와, 로봇이 그 목표를 아직 추적 중이라고 보고하는 경우는 횟수 제한을 받지 않는다(간격 제한만).
  Agent가 취소를 접수(ACCEPTED)했는데 종료 결과가 없고 목표가 계속 추적되면, 관리자의 '새' 수동 요청은 간격이 지난 뒤 새 취소 명령을
  만든다(manual_retry_allowed). 자동 호출자에게는 열리지 않는다. 같은 request_id의 재전송은 어느 경우에도 명령을 늘리지 않는다.
  이 제한은 취소 명령에만 있다. disarm·맵핑 PAUSE/STOP과 게이트·Edge의 정지 경로에는 적용되지 않는다. 취소·disarm은 소프트웨어
  요청이며 물리 비상정지(E-Stop)가 아니다.
- 불확실 임무(RECONCILIATION_REQUIRED)는 취소를 보내도 상태를 CANCELING으로 바꾸지 않는다. 복구 절차는 불확실 상태에서만 시작할 수
  있으므로, 상태를 바꾸면 "취소 중"에 갇혀 복구할 수 없게 된다.
"""
import json
import re
import time
import uuid

from .distributed import runtime_view

CANCEL_RETRY_MIN_S = 5.0        # 같은 임무의 취소 명령 사이 최소 간격
CANCEL_AUTO_MAX = 3             # 자동 호출자(RMF·Lease 상실·맵핑 감지·방문객)의 취소 명령 상한(추적 중인 목표는 예외)
CANCEL_RESULT_GRACE_S = 15.0    # 접수(ACCEPTED) 뒤 종료 결과를 기다리는 여유. 게이트 cancel_timeout 5 s보다 길다.
NAV_OPEN = "status NOT IN ('SUCCEEDED','FAILED','CANCELED','REJECTED','EXPIRED')"


class CancelPolicyMixin:
    def _cancel_commands(self, mission_id):
        return self.db.q("SELECT * FROM commands WHERE mission_id=? AND type='cancel_mission' ORDER BY seq", (mission_id,))

    @staticmethod
    def _cancel_open(c, now):
        """아직 결과가 나올 수 있는 취소 명령인가."""
        if c['status'] in ('PENDING', 'SENT'):
            return now < (c['expires_at'] or 0)
        if c['status'] in ('ACCEPTED', 'EXECUTING'):
            return now < max(c['expires_at'] or 0, c['acked_at'] or 0) + CANCEL_RESULT_GRACE_S
        return False

    def _goal_tracked(self, robot_id, mission_id):
        """Agent의 최신(2 s 이내) 보고가 이 임무의 항법 명령을 추적 중이라고 하는가. 모르면 False(추정하지 않는다)."""
        r = self.robots.get(robot_id) or {}
        ts = r.get('state_ts')
        if not r.get('online') or not ts or time.time() - ts > 2.0:
            return False
        active = ((r.get('state') or {}).get('execution') or {}).get('active')
        if not isinstance(active, dict) or active.get('mission_id') != mission_id:
            return False
        # 임무 이름만 같고 명령이 다르면(다른 세대의 목표) 이 임무의 추적으로 보지 않는다.
        return bool(self.db.one("SELECT 1 AS x FROM commands WHERE command_id=? AND mission_id=? AND type='navigate_to_pose'",
                                (str(active.get('command_id')), mission_id)))

    def cancel_view(self, m):
        """화면·RMF에 보이는 취소 상태. CONFIRMED는 임무가 실제로 CANCELED로 끝난 경우뿐이다."""
        cmds, now = self._cancel_commands(m['mission_id']), time.time()
        last = cmds[-1] if cmds else None
        tracked = m['status'] not in ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED', 'EXPIRED') and self._goal_tracked(m['robot_id'], m['mission_id'])
        retry = manual = False
        if m['status'] in ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED', 'EXPIRED'):
            state = 'CONFIRMED' if m['status'] == 'CANCELED' else ('NOT_CANCELED' if m['cancel_requested'] else 'NONE')
        elif last is None:
            state = 'NONE'
        elif self._cancel_open(last, now):
            state = 'PENDING'
            # 전달 전·미접수(PENDING/SENT)는 서버가 같은 명령을 다시 보내므로 새 명령이 필요 없다. 접수 뒤 결과가 없고, 같은 게이트
            # 세션에서 목표가 계속 추적될 때만 관리자의 새 요청을 허용한다.
            manual = (last['status'] in ('ACCEPTED', 'EXECUTING') and tracked and now - last['created_at'] >= CANCEL_RETRY_MIN_S
                      and not self._mission_session_lost(m))
        else:
            moot = last['status'] == 'REJECTED' and str(last['detail'] or '').startswith('NOTHING_TO_CANCEL')
            state = 'NOTHING_TO_CANCEL' if moot else 'UNCONFIRMED'
            waited = now - last['created_at'] >= CANCEL_RETRY_MIN_S
            retry = waited and (tracked or (not moot and len(cmds) < CANCEL_AUTO_MAX))
        return {'requested': bool(m['cancel_requested']), 'attempts': len(cmds), 'state': state, 'goal_tracked': tracked,
                'auto_retry_allowed': retry, 'manual_retry_allowed': manual, 'last_detail': last['detail'] if last else None}

    def distributed_cancel(self, m, requested_by, request_id=None, operator=False):
        """QUEUED·종료가 아닌 분산 임무의 취소. 새 명령을 만들었으면 True. 임무를 종료 상태로 만들지 않는다."""
        mid, now = m['mission_id'], time.time()
        self.db.x('UPDATE missions SET cancel_requested=1 WHERE mission_id=?', (mid,))
        key = None
        if request_id is not None:
            key = f'cancelreq:{mid}:{requested_by}:{request_id}'
            if self.db.one('SELECT 1 AS x FROM meta WHERE k=?', (key,)):
                return False                                    # 같은 요청의 재전송: 아무것도 새로 만들지 않는다
        cmds = self._cancel_commands(mid)
        create = True
        if cmds:
            view = self.cancel_view(dict(m, cancel_requested=1))
            last = cmds[-1]
            if view['state'] == 'PENDING' and not (operator and view['manual_retry_allowed']):
                create = False
            elif now - last['created_at'] < CANCEL_RETRY_MIN_S:
                create = False
            elif not operator and not view['auto_retry_allowed']:
                create = False
        if not create:
            # 진행 중인 취소에 합류한 요청 ID만 기억한다. 간격·횟수 제한으로 보류한 요청은 나중에 같은 ID로 다시 올 수 있게 남기지 않는다.
            if key and cmds and self._cancel_open(cmds[-1], now):
                self.db.x('INSERT OR REPLACE INTO meta(k,v) VALUES(?,?)', (key, cmds[-1]['command_id']))
            return False
        cid = 'c_' + uuid.uuid4().hex[:12]
        self.db.x('INSERT INTO commands(command_id,robot_id,mission_id,type,payload_json,status,seq,created_at,expires_at) VALUES(?,?,?,?,?,?,?,?,?)',
                  (cid, m['robot_id'], mid, 'cancel_mission', json.dumps({'mission_id': mid}), 'PENDING', self.db.next_seq('cmd_seq'),
                   now, now + self.cfg.command_ttl_s))
        if key:
            self.db.x('INSERT OR REPLACE INTO meta(k,v) VALUES(?,?)', (key, cid))
        self.db.event('mission_cancel_requested', f'cancel #{len(cmds) + 1} requested by {requested_by}', m['robot_id'], mid)
        if m['status'] != 'RECONCILIATION_REQUIRED':
            self._set_mission(mid, 'CANCELING', 'cancel command queued for the robot')
        return True

    # ------------------------------------------------------------ [D12] 일반 운영자: 담당 로봇의 임무 취소·정지 요청
    # 사용자 승인(2026-11-30) 4조건: ① 계정에 지정된 로봇만(미지정 거부) ② 담당 로봇 임무 취소. RMF·안내 임무는 재실행 없음을 확인한
    # 출처만 연다 ③ 정지는 disarm → mapping_stop 고정(관리자 arm도 해제, 일시정지 없음) ④ 5초 간격은 취소 재전송에만.
    OPERATOR_CANCEL_SOURCES = ('web', 'guide')            # 'rmf'는 실제 RMF core에서 재배정이 없음을 확인한 뒤에 더한다

    @staticmethod
    def mission_source(m):
        if str(m['created_by']).startswith('rmf'):
            return 'rmf'
        return 'guide' if str(m['idempotency_key'] or '').startswith('guide-') else 'web'

    def _refuse_operator(self, principal, robot_id, mission_id, action, status, code, message):
        from .service import ApiError
        self.db.event('operator_request_refused', f'{principal.name}: {action} refused ({code})', robot_id, mission_id, level='warning',
                      data={'actor': principal.name, 'role': principal.role, 'actor_robot_scope': principal.robot_id, 'action': action,
                            'decision': 'REFUSED', 'reason': code})
        raise ApiError(status, code, message)

    def _require_robot_scope(self, principal, robot_id, mission_id, action):
        if principal.role == 'admin':
            return
        if principal.role != 'operator' or not principal.robot_id or principal.robot_id != robot_id:
            self._refuse_operator(principal, robot_id, mission_id, action, 403, 'forbidden',
                                  '담당 로봇이 지정된 운영자만 그 로봇에 요청할 수 있습니다')

    def operator_cancel(self, mission_id, principal, body):
        from .service import ApiError, MISSION_TERMINAL
        request_id = body.get('request_id') if isinstance(body, dict) else None
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
            raise ApiError(400, 'bad_request_id', 'request_id must be a string of 1..128 chars')
        with self.lock:                                   # 대상 로봇·출처 확인과 취소 접수를 같은 잠금에서 한다
            m = self.db.one('SELECT * FROM missions WHERE mission_id=?', (mission_id,))
            if m is None:
                raise ApiError(404, 'unknown_mission', 'no such mission')
            self._require_robot_scope(principal, m['robot_id'], mission_id, 'mission_cancel')
            source = self.mission_source(m)
            if source not in self.OPERATOR_CANCEL_SOURCES:
                self._refuse_operator(principal, m['robot_id'], mission_id, 'mission_cancel', 409, 'operator_cancel_not_enabled',
                                      '이 출처(RMF)의 임무는 재배정이 없음을 확인하기 전이라 운영자가 취소할 수 없습니다. 정지 요청을 쓰거나 관리자에게 알리세요')
            view = self.cancel_mission(mission_id, principal.name, request_id=request_id, operator=True)
            self.db.event('operator_mission_cancel', f'{principal.name}: cancel requested', m['robot_id'], mission_id,
                          data={'actor': principal.name, 'role': principal.role, 'actor_robot_scope': principal.robot_id, 'action': 'mission_cancel',
                                'request_id': request_id, 'source': source,
                                'decision': 'ALREADY_TERMINAL' if m['status'] in MISSION_TERMINAL else 'ACCEPTED'})
            return view

    def operator_stop_request(self, robot_id, principal, body):
        """disarm → mapping_stop 두 명령을 한 트랜잭션으로 만든다. 접수는 정지 확인이 아니다. 첫 요청은 지연·간격 제한이 없다."""
        from .service import ApiError, MISSION_TERMINAL
        if not isinstance(body, dict) or set(body) != {'request_id'} or not isinstance(body['request_id'], str) \
                or not re.fullmatch(r'[A-Za-z0-9_.-]{1,128}', body['request_id']):
            raise ApiError(400, 'bad_request', 'body must be {"request_id": "..."} only')
        request_id = body['request_id']
        if principal.role not in ('admin', 'operator'):
            raise ApiError(403, 'forbidden', 'role may not request a stop')
        with self.lock:
            self._require_robot_scope(principal, robot_id, None, 'robot_stop')
            if not self.gate_enabled():
                raise ApiError(409, 'stop_request_unsupported', 'Central 목표 게이트 구성에서만 지원합니다. 현장 비상정지를 사용하세요')
            r = self.robots.get(robot_id)
            if r is None:
                raise ApiError(404, 'unknown_robot', 'unknown robot')
            key = f'stoprequest:{principal.name}:{request_id}'
            with self.db.transaction():
                old = self.db.one('SELECT v FROM meta WHERE k=?', (key,))
                if old:
                    record = json.loads(old['v'])
                    if record['robot_id'] != robot_id:
                        raise ApiError(409, 'request_id_conflict', 'request_id already used for another robot')
                    return dict(self.stop_request_view(robot_id, principal, request_id), duplicate=True)
                view = runtime_view(r)
                if view['central'] != 'ONLINE':
                    offline = True
                else:
                    offline = False
                    now, commands = time.time(), []
                    for op in ('disarm', 'mapping_stop'):
                        cid = 'c_' + uuid.uuid4().hex[:12]
                        payload = {'op': op, 'name': '', 'central_session': view['central_session'], 'map_id': view['map_id'],
                                   'operator': principal.name, 'lease_epoch': None, 'stop_request_id': request_id}
                        self.db.x('INSERT INTO commands(command_id,robot_id,mission_id,type,payload_json,status,seq,created_at,expires_at) '
                                  'VALUES(?,?,?,?,?,?,?,?,?)', (cid, robot_id, None, 'distributed_op', json.dumps(payload), 'PENDING',
                                                               self.db.next_seq('cmd_seq'), now, now + 10.0))
                        commands.append(cid)
                    active = [x['mission_id'] for x in self.db.q('SELECT mission_id,status FROM missions WHERE robot_id=?', (robot_id,))
                              if x['status'] not in MISSION_TERMINAL]
                    record = {'actor': principal.name, 'role': principal.role, 'actor_robot_scope': principal.robot_id, 'action': 'robot_stop',
                              'request_id': request_id, 'robot_id': robot_id, 'missions': active, 'requested_at': now,
                              'command_ids': commands, 'central_session': view['central_session'], 'decision': 'ACCEPTED', 'result': None}
                    self.db.x('INSERT INTO meta(k,v) VALUES(?,?)', (key, json.dumps(record)))
                    self.db.event('operator_stop_request', f'{principal.name}: robot stop requested (disarm, mapping_stop)', robot_id,
                                  level='warning', data=record)
            if offline:
                self.db.event('operator_stop_request', f'{principal.name}: robot stop NOT SENT (Central offline)', robot_id, level='error',
                              data={'actor': principal.name, 'role': principal.role, 'request_id': request_id, 'decision': 'NOT_SENT'})
                raise ApiError(409, 'central_offline', 'NOT_SENT: Central 보고가 없어 정지 요청을 보내지 못했습니다. 현장 비상정지를 사용하세요')
            return self.stop_request_view(robot_id, principal, request_id)

    def stop_request_view(self, robot_id, principal, request_id):
        """REQUESTED → STOP_CONFIRMED / UNCONFIRMED. 확인은 두 명령의 성공과 지금 게이트의 arm 해제·맵핑 STOPPED·활성 목표 없음이
        모두 맞을 때뿐이다(게이트의 STOPPED는 요청 뒤 odometry 정지 확인). 물리 정지·E-Stop 확인이 아니다."""
        from .service import ApiError
        self._require_robot_scope(principal, robot_id, None, 'robot_stop')
        with self.lock:
            key = f'stoprequest:{principal.name}:{request_id}'
            row = self.db.one('SELECT v FROM meta WHERE k=?', (key,))
            record = json.loads(row['v']) if row else None
            if not record or record['robot_id'] != robot_id:
                raise ApiError(404, 'unknown_request', 'no such stop request')
            commands = [self.db.one('SELECT command_id,status,detail,expires_at,payload_json FROM commands WHERE command_id=?', (c,))
                        for c in record['command_ids']]
            if record.get('result') is None:
                r = self.robots.get(robot_id) or {}
                central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
                gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
                view = runtime_view(r) if r else {}
                gate_stopped = (view.get('central') == 'ONLINE' and view.get('central_session') == record['central_session']
                                and gate.get('armed') is False and gate.get('mapping') == 'STOPPED' and not gate.get('active'))
                statuses = [c['status'] for c in commands]
                result = None
                if statuses == ['SUCCEEDED', 'SUCCEEDED'] and gate_stopped:
                    result = 'STOP_CONFIRMED'
                elif any(s in ('FAILED', 'REJECTED', 'CANCELED', 'EXPIRED', 'RECONCILIATION_REQUIRED') for s in statuses) \
                        or time.time() - record['requested_at'] > 40.0:
                    result = 'UNCONFIRMED'
                if result:
                    record.update(result=result, result_at=time.time())
                    with self.db.transaction():
                        self.db.x('UPDATE meta SET v=? WHERE k=?', (json.dumps(record), key))
                        self.db.event('operator_stop_result', f'robot stop {result}', robot_id, level='info' if result == 'STOP_CONFIRMED' else 'error',
                                      data={'request_id': request_id, 'result': result, 'commands': [(c['command_id'], c['status']) for c in commands]})
            return {'robot_id': robot_id, 'request_id': request_id, 'state': record.get('result') or 'REQUESTED',
                    'commands': [{'op': json.loads(c['payload_json'])['op'], 'command_id': c['command_id'], 'status': c['status'], 'detail': c['detail']}
                                 for c in commands],
                    'notice': '소프트웨어 요청이며 물리 비상정지가 아닙니다. 확인되지 않으면 현장 비상정지를 사용하세요.'}

    def settle_unconfirmed_cancels(self):
        """결과를 기다릴 수 있는 취소가 하나도 없는 CANCELING 임무는 '결과 불명'으로 돌린다. 취소 완료로 바꾸지 않는다."""
        now = time.time()
        for m in self.db.q("SELECT * FROM missions WHERE status='CANCELING'"):
            if not self.distributed_admission(m['mission_id']):
                continue
            cmds = self._cancel_commands(m['mission_id'])
            if any(self._cancel_open(c, now) for c in cmds):
                continue
            reason = 'cancel not confirmed: no pending cancel command can still report a result'
            for c in self.db.q(f"SELECT * FROM commands WHERE mission_id=? AND type='navigate_to_pose' AND {NAV_OPEN}", (m['mission_id'],)):
                self.require_reconciliation(c, reason)
            self._set_mission(m['mission_id'], 'RECONCILIATION_REQUIRED', reason, only_not_terminal=True)

    def unresolved_block(self, robot_id):
        """실제 결과를 모르는 이전 이동이 있으면 그 사유(없으면 None). 있으면 새 이동·승인(arm)·맵핑 시작을 받지 않는다."""
        r = self.robots.get(robot_id) or {}
        if self.drive_revocation(robot_id) is not None:      # [B1] 폐기 중: 새 임무·승인·맵핑 시작과 대기 명령 전달을 막는다
            return 'DRIVE_AUTHORITY_REVOKE_PENDING'
        generation = self.generation_block(robot_id)         # [D17] 지금의 Lease가 이 시스템 세대의 것이 아니면 열지 않는다
        if generation:
            return generation
        if self.db.one('SELECT 1 AS x FROM meta WHERE k=?', (f'reconciliation_block:{robot_id}',)):
            return 'UNKNOWN_ACTIVE_MISSION_OWNERSHIP'
        if self.db.one("SELECT 1 AS x FROM commands WHERE robot_id=? AND type='navigate_to_pose' AND status='RECONCILIATION_REQUIRED'", (robot_id,)) \
                or self.db.one("SELECT 1 AS x FROM missions WHERE robot_id=? AND status='RECONCILIATION_REQUIRED'", (robot_id,)):
            return 'PREVIOUS_MISSION_OUTCOME_UNKNOWN'
        if r.get('reconciliation_required'):
            return 'ROBOT_RECONCILIATION_REQUIRED'
        return None

    def _mission_session_lost(self, m):
        """임무가 묶인 게이트 세션이 지금과 다르거나 지금 세션을 모르면 참(수동 재시도 창을 열지 않는다)."""
        robot = self.robots.get(m['robot_id'])
        session = runtime_view(robot)['central_session'] if robot else None
        return not session or self.central_session_lost(m['robot_id'], self.distributed_admission(m['mission_id']), session)

    def central_session_lost(self, robot_id, admission, central_session):
        """임무가 묶인 게이트 세션과 지금 세션이 다른가. 지금 값을 모르면 False."""
        bound = (admission or {}).get('context', {}).get('central_session')
        return bool(central_session and bound and central_session != bound)
