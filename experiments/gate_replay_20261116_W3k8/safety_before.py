"""Server-side fail-closed admission for reported navigation safety context.

Agent execution-time validation is still required: HTTP delivery is not atomic with ROS execution.
"""
import json
import math
import time

class SafetyMixin:
    def safety_context(self, robot_id):
        r = self.robots.get(robot_id) or {}
        state = r.get('state') or {}
        gate = state.get('safety_gate')
        gate = gate if isinstance(gate, dict) else {}
        if not r.get('online') or not r.get('reconciled') or r.get('reconciliation_required'):
            return None
        if self.db.one("SELECT 1 FROM missions WHERE robot_id=? AND status='RECONCILIATION_REQUIRED'", (robot_id,)) or self.db.one('SELECT 1 FROM meta WHERE k=?', ('reconciliation_block:'+robot_id,)):
            return None
        if self.db.one('SELECT 1 FROM meta WHERE k=?', ('safety_epoch_invalid:'+robot_id,)):
            return None
        agent = r.get('agent') or {}
        if type(agent.get('protocol_version')) is not int or agent['protocol_version'] != 2 or type(agent.get('safety_contract_version')) is not int or agent['safety_contract_version'] != 1 or not valid_id(agent.get('boot_id')):
            return None
        ttl = self.cfg.command_ttl_s
        if not finite_number(ttl) or ttl <= 0: return None
        ts = r.get('state_ts')
        if not finite_number(ts) or not 0 <= time.time()-ts <= min(2.0, self.cfg.offline_after_s):
            return None
        age = gate.get('age_s')
        if not finite_number(age) or age < 0 or age + (time.time()-ts) > 2.0:
            return None
        if gate.get('status') != 'NORMAL' or gate.get('fault_latched') is not False or gate.get('cmd_blocked') is not False or gate.get('movement_permitted') is not True:
            return None
        if 'fault_epoch_pending' in gate and (type(gate['fault_epoch_pending']) is not int or gate['fault_epoch_pending'] != 0):
            return None
        epoch = gate.get('fault_epoch')
        gate_boot = gate.get('boot_id')
        revision = state.get('operation_revision')
        if not valid_id(gate_boot) or not valid_epoch(revision):
            return None
        if not valid_epoch(epoch) or state.get('operation_mode') != 'NAVIGATION':
            return None
        me, le = state.get('map_epoch'), state.get('localization_epoch')
        mv = state.get('map_version_id')
        if not valid_epoch(me) or not valid_epoch(le) or not valid_id(mv) or state.get('localization_map_version_id') != mv or state.get('map_verified') is not True or state.get('localization_status') != 'CONFIRMED':
            return None
        execution = state.get('execution')
        if not isinstance(execution,dict) or 'active' not in execution or not isinstance(execution.get('nav2_goals'),dict):
            return None
        goals=execution['nav2_goals']
        goal_age = goals.get('age_s')
        if goals.get('known') is not True or goals.get('received_status_array') is not True or type(goals.get('active_count')) is not int or goals['active_count'] < 0:
            return None
        if not finite_number(goal_age) or goal_age < 0 or goal_age + (time.time()-ts) > 2.0:
            return None
        return {'boot':r['agent']['boot_id'],'gate_boot_id':gate_boot,'fault_epoch':epoch,'operation_revision':revision,'map_epoch':me,'localization_epoch':le,'map_version_id':mv}

    def invalidate_movement(self, robot_id, reason):
        """Caller holds Fleet.lock then DB.transaction. Never infer delivered outcome."""
        rows=self.db.q("SELECT * FROM commands WHERE robot_id=? AND type='navigate_to_pose' AND status NOT IN ('SUCCEEDED','FAILED','CANCELED','REJECTED','EXPIRED')",(robot_id,))
        for c in rows:
            if c['status']=='PENDING' and c['attempts']==0:
                self.db.x("UPDATE commands SET status='REJECTED', detail=? WHERE command_id=?",(reason,c['command_id']))
                self._set_mission(c['mission_id'],'FAILED',reason)
            else:
                self.require_reconciliation(c, reason)
                self.robots[robot_id]['reconciliation_required']=True
        for m in self.db.q("SELECT mission_id FROM missions WHERE robot_id=? AND status='QUEUED'",(robot_id,)):
            self._set_mission(m['mission_id'],'FAILED',reason)

    def mission_authorized(self, mission, context):
        if not context:
            return False
        raw=self.db.one('SELECT v FROM meta WHERE k=?',('admission:'+mission['mission_id'],))
        if not raw:
            return False
        try: admission=json.loads(raw['v'])
        except (TypeError,ValueError): return False
        if not isinstance(admission, dict): return False
        lease=self.lease_view(mission['robot_id'])
        return bool(lease and lease['owner']==mission['created_by'] and valid_epoch(admission.get('lease_epoch')) and
                    lease['epoch']==admission.get('lease_epoch') and admission.get('context')==context)

    def command_context_valid(self, command, mission, context):
        try:
            payload = json.loads(command['payload_json'])
            c = payload['safety_context']
            lease = self.lease_view(mission['robot_id'])
            if type(c.get('version')) is not int or c['version'] != 1 or not lease: return False
            if any(not valid_epoch(c.get(k)) for k in ('fault_epoch','operation_revision','map_epoch','localization_epoch','lease_epoch')): return False
            if any(not valid_id(c.get(k)) for k in ('server_boot_id','agent_boot_id','gate_boot_id','map_version_id','lease_owner')): return False
            for key in ('issued_at','expires_at'):
                if not finite_number(c.get(key)) or c[key] <= 0: return False
            return (c['server_boot_id'] == self.boot_id and c['agent_boot_id'] == context['boot'] and
                    all(c[k] == context[k] for k in ('gate_boot_id','fault_epoch','operation_revision','map_epoch','localization_epoch','map_version_id')) and
                    c['lease_epoch'] == lease['epoch'] and c['lease_owner'] == lease['owner'] and
                    c['operation_mode'] == 'NAVIGATION' and c['localization_status'] == 'CONFIRMED' and
                    c['issued_at'] == command['created_at'] and c['expires_at'] == command['expires_at'] and c['issued_at'] < c['expires_at'])
        except (ValueError, TypeError, KeyError, AttributeError):
            return False

def valid_id(value):
    return isinstance(value, str) and bool(value.strip()) and len(value) <= 256

def valid_epoch(value):
    return type(value) is int and 0 <= value < 2**63

def finite_number(value):
    try: return type(value) in (int, float) and math.isfinite(value)
    except OverflowError: return False
