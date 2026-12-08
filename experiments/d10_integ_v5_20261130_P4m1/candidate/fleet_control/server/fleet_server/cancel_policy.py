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
