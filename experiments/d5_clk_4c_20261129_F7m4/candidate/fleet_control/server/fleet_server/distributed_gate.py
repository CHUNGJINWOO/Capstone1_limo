"""D5 Central 목표 게이트 연결(Fleet 서버 쪽). `--central-goal-gate`를 켰을 때만 동작하고, 끄면 D4의 차단이 그대로다.

책임 분리: Fleet은 인증·역할·Lease·멱등 키·지도 참조 결속과 임무 기록을 맡는다. 목표의 지도·costmap·위치·센서·경로 판정과
Nav2 목표 소유·취소는 Central 목표 게이트, 이동 승인·정지의 최종 권위는 Edge Gate다. 서버의 판정은 화면 표시와 1차 거부일 뿐이다.
상태 근거: Robot Agent가 보고하는 state.distributed.central.goal_gate(게이트가 낸 상태를 옮긴 것). 보고가 오래되면 연결 없음으로 본다.
세대 결속: 임무는 접수 순간의 central_session·Edge boot/session/epoch·map_id/version·arm_id와 Lease에 묶이고, 하나라도 달라지면
전달하지 않는다. 전달된 임무의 Lease가 사라지면 취소 명령을 보낸다. 서버 재시작 시 이전 임무는 기존 규칙대로 무효화된다.
"""
import json
import math
import time
import uuid

from .distributed import runtime_view

IDENTITY = ('central_session', 'edge_boot', 'edge_session', 'edge_epoch', 'map_id', 'map_version', 'arm_id')
OPS = ('arm', 'disarm', 'mapping_start', 'mapping_pause', 'mapping_resume', 'mapping_stop', 'save', 'confirm_localization')


class DistributedGate:
    def gate_enabled(self):
        return bool(getattr(self.cfg, 'distributed_d4', False) and getattr(self.cfg, 'central_goal_gate', False))

    def distributed_view(self, r):
        """화면 표시용 투영. 게이트 연결이 켜지고 게이트가 준비 상태일 때만 motion_allowed를 참으로 보인다(실제 권위는 게이트·Edge)."""
        view = runtime_view(r)
        if self.gate_enabled():
            ctx, reasons = self.gate_context(r['robot_id'])
            central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
            gate = central.get('goal_gate') if isinstance(central.get('goal_gate'), dict) else {}
            view.update(goal_gate_connected=True, motion_allowed=ctx is not None, block_reasons=reasons,
                        drive_authority=gate.get('drive_authority') is True,
                        goal_gate={k: gate.get(k) for k in ('state', 'armed', 'arm_id', 'mapping', 'active', 'last_reject', 'last_invalidation')})
        return view

    def gate_context(self, robot_id):
        """(결속 문맥 또는 None, 차단 사유 목록). 게이트가 보고한 사유를 그대로 전달한다(임의의 '정상' 보정 없음)."""
        r = self.robots.get(robot_id)
        if not r:
            return None, ['UNKNOWN_ROBOT']
        view = runtime_view(r)
        if view['central'] != 'ONLINE' or view['edge'] != 'ONLINE':
            return None, ['CENTRAL_%s' % view['central'], 'EDGE_%s' % view['edge']]
        central = ((r.get('state') or {}).get('distributed') or {}).get('central') or {}
        gate = central.get('goal_gate')
        if not isinstance(gate, dict):
            return None, ['GOAL_GATE_REPORT_MISSING']
        reasons = [str(x)[:160] for x in gate.get('block_reasons', []) if isinstance(x, str)][:12]
        if gate.get('armed') is not True or not isinstance(gate.get('arm_id'), str):
            reasons = reasons or ['NOT_ARMED']
        ctx = {'central_session': view['central_session'], 'edge_boot': view['edge_boot'], 'edge_session': view['edge_session'],
               'edge_epoch': view['edge_epoch'], 'map_id': view['map_id'], 'map_version': view['map_version'],
               'arm_id': gate.get('arm_id'), 'gate_state': gate.get('state')}
        missing = [k for k in IDENTITY if ctx.get(k) in (None, '')]
        if missing:
            reasons.append('GATE_CONTEXT_INCOMPLETE:' + ','.join(missing))
        return (None if reasons else ctx), reasons

    def create_distributed_mission(self, robot_id, goal, idempotency_key, note, created_by, lease_epoch, lease_id, map_ref):
        """호출자가 Fleet 잠금·트랜잭션 안에서 Lease 소유와 멱등 키를 이미 확인한 상태로 부른다."""
        from .service import ApiError
        ctx, reasons = self.gate_context(robot_id)
        if ctx is None:
            raise ApiError(409, 'central_goal_gate_not_ready', '; '.join(reasons)[:400])
        if ctx['gate_state'] != 'IDLE':
            raise ApiError(409, 'central_goal_busy', 'Central 게이트에 활성 목표가 있습니다')
        if map_ref != (ctx['map_id'], ctx['map_version']):
            raise ApiError(409, 'map_binding_mismatch', '요청 지도와 Central의 현재 지도가 다릅니다')
        lease = self.lease_view(robot_id)
        if not lease or (lease['owner'], lease['epoch'], lease['lease_id']) != (created_by, lease_epoch, lease_id):
            raise ApiError(409, 'lease_required', 'current lease id, epoch and owner required')
        if self.db.one("SELECT 1 AS x FROM missions WHERE robot_id=? AND status IN ('QUEUED','DISPATCHED','ACCEPTED','EXECUTING','CANCELING','RECONCILIATION_REQUIRED')", (robot_id,)):
            raise ApiError(409, 'robot_busy', '이전 임무가 끝나지 않았습니다')
        mid = 'm_' + uuid.uuid4().hex[:12]
        now = time.time()
        self.db.x('INSERT INTO missions(mission_id,robot_id,type,goal_json,idempotency_key,status,detail,created_by,note,created_at,updated_at) VALUES(?,?,?,?,?,?,?,?,?,?,?)',
                  (mid, robot_id, 'navigate_to_pose', json.dumps(goal), idempotency_key, 'QUEUED', 'created (Central gate judges execution)', created_by, note, now, now))
        self.db.x('INSERT INTO meta(k,v) VALUES(?,?)', ('admission:' + mid, json.dumps(
            {'distributed': True, 'context': ctx, 'lease_epoch': lease_epoch, 'lease_id': lease_id, 'lease_owner': created_by})))
        self.db.event('mission_created', f'distributed mission {mid} -> ({goal["x"]:.2f}, {goal["y"]:.2f}) by {created_by}', robot_id, mid)
        return mid

    def distributed_admission(self, mission_id):
        row = self.db.one('SELECT v FROM meta WHERE k=?', ('admission:' + mission_id,))
        try:
            a = json.loads(row['v']) if row else None
        except (TypeError, ValueError):
            return None
        return a if isinstance(a, dict) and a.get('distributed') is True else None

    def distributed_lease_ok(self, robot_id, adm):
        lease = self.lease_view(robot_id)
        return bool(lease and (lease['owner'], lease['epoch'], lease['lease_id']) == (adm['lease_owner'], adm['lease_epoch'], adm['lease_id']))

    def distributed_admission_ok(self, robot_id, adm):
        """전달 직전 재확인: Lease와 결속 문맥이 접수 때와 같고 게이트가 여전히 비어 있어야 한다."""
        ctx, _ = self.gate_context(robot_id)
        return bool(adm and ctx and self.distributed_lease_ok(robot_id, adm)
                    and all(ctx[k] == adm['context'].get(k) for k in IDENTITY))

    def dispatch_distributed(self, robot_id, mission):
        adm = self.distributed_admission(mission['mission_id'])
        if not self.distributed_admission_ok(robot_id, adm):
            self.invalidate_movement(robot_id, 'Central/Edge 세대·지도·arm·Lease가 접수 후 바뀌었거나 차단됨')
            return
        if self.db.one("SELECT 1 AS x FROM commands WHERE mission_id=? AND type='navigate_to_pose'", (mission['mission_id'],)):
            return
        lease = self.lease_view(robot_id)
        now = time.time()
        cid = 'c_' + uuid.uuid4().hex[:12]
        expires = min(now + 30.0, lease['expires_at'])
        source = 'guidance' if str(adm['lease_owner']).startswith('rmf') else 'operator'
        context = {**adm['context'], 'lease_id': adm['lease_id'], 'lease_epoch': adm['lease_epoch'], 'source': source}
        self.db.x('INSERT INTO commands(command_id,robot_id,mission_id,type,payload_json,status,seq,created_at,expires_at) VALUES(?,?,?,?,?,?,?,?,?)',
                  (cid, robot_id, mission['mission_id'], 'navigate_to_pose', json.dumps(
                      {'goal': json.loads(mission['goal_json']), 'distributed_context': context}),
                   'PENDING', self.db.next_seq('cmd_seq'), now, expires))
        self.db.event('command_created', f'distributed command {cid} for mission {mission["mission_id"]}', robot_id, mission['mission_id'])

    def check_distributed_missions(self, robot_id):
        """상태 보고마다: Lease를 잃은 진행 임무는 취소를 요청한다(취소 접수 ≠ 실제 종료, 종료는 게이트 결과로만 반영)."""
        for m in self.db.q("SELECT * FROM missions WHERE robot_id=? AND status IN ('DISPATCHED','ACCEPTED','EXECUTING')", (robot_id,)):
            adm = self.distributed_admission(m['mission_id'])
            if adm and not self.distributed_lease_ok(robot_id, adm) and not m['cancel_requested']:
                self.cancel_mission(m['mission_id'], 'lease-lost')

    def request_distributed_op(self, robot_id, principal, body):
        """관리자 전용 운영 요청(arm·disarm·맵핑·저장·위치 확정). 결과는 Agent의 ACK와 게이트 상태로 확인한다."""
        from .service import ApiError
        if not self.gate_enabled():
            raise ApiError(409, 'central_goal_gate_unavailable', 'Central 목표 게이트 연결이 꺼져 있습니다')
        if principal.role != 'admin':
            raise ApiError(403, 'forbidden', 'admin only')
        op = body.get('op') if isinstance(body, dict) else None
        if op not in OPS:
            raise ApiError(400, 'bad_op', 'op must be one of ' + ','.join(OPS))
        name = body.get('name', '')
        if op == 'save' and not (isinstance(name, str) and name.replace('_', '').replace('-', '').isalnum() and len(name) <= 64):
            raise ApiError(400, 'bad_name', 'save requires a simple name')
        with self.lock, self.db.transaction():
            r = self.robots.get(robot_id)
            if r is None:
                raise ApiError(404, 'unknown_robot', 'unknown robot')
            lease = self.lease_view(robot_id)
            # 정지 방향(disarm·pause·stop)은 Lease 없이도 받는다. 이동을 여는 방향은 관리자 본인의 Lease가 필요하다.
            if op not in ('disarm', 'mapping_pause', 'mapping_stop') and (not lease or lease['owner'] != principal.name
                                                                         or body.get('lease_epoch') != lease['epoch']):
                raise ApiError(409, 'lease_required', '관리자 본인의 현재 Lease가 필요합니다')
            view = runtime_view(r)
            if view['central'] != 'ONLINE':
                raise ApiError(409, 'central_offline', 'Central 상태 보고가 없습니다')
            now = time.time()
            cid = 'c_' + uuid.uuid4().hex[:12]
            payload = {'op': op, 'name': name, 'central_session': view['central_session'], 'map_id': view['map_id'],
                       'operator': principal.name, 'lease_epoch': lease['epoch'] if lease else None}
            self.db.x('INSERT INTO commands(command_id,robot_id,mission_id,type,payload_json,status,seq,created_at,expires_at) VALUES(?,?,?,?,?,?,?,?,?)',
                      (cid, robot_id, None, 'distributed_op', json.dumps(payload), 'PENDING', self.db.next_seq('cmd_seq'), now, now + 10.0))
            self.db.event('distributed_op', f'{principal.name}: {op}', robot_id)
        return {'command_id': cid, 'status': 'PENDING', 'op': op}

    def distributed_command_view(self, robot_id, command_id):
        c = self.db.one("SELECT command_id,type,status,detail FROM commands WHERE command_id=? AND robot_id=? AND type='distributed_op'",
                        (command_id, robot_id))
        from .service import ApiError
        if c is None:
            raise ApiError(404, 'unknown_command', 'no such distributed operation')
        return c
