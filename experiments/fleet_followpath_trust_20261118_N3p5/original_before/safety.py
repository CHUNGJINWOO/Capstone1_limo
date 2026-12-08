"""Server-side fail-closed admission for reported navigation safety context.

Agent execution-time validation is still required: HTTP delivery is not atomic with ROS execution.
"""
import json
import math
import time

class SafetyMixin:
    def safety_context(self, robot_id, *, operator_terminal_review=False, active_continuation=False):
        r = self.robots.get(robot_id) or {}
        state = r.get('state') or {}
        gate = state.get('safety_gate')
        gate = gate if isinstance(gate, dict) else {}
        if not r.get('online') or not r.get('reconciled') or (r.get('reconciliation_required') and not operator_terminal_review):
            return None
        if self.db.one("SELECT 1 FROM missions WHERE robot_id=? AND status='RECONCILIATION_REQUIRED'", (robot_id,)) or self.db.one('SELECT 1 FROM meta WHERE k=?', ('reconciliation_block:'+robot_id,)):
            return None
        if self.db.one('SELECT 1 FROM meta WHERE k=?', ('safety_epoch_invalid:'+robot_id,)):
            return None
        if self.db.one('SELECT 1 FROM meta WHERE k=?', ('gate_boot_reconciliation:'+robot_id,)):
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
        pending_continuation = (active_continuation and gate.get('status') == 'STALL_PENDING'
                                and gate.get('safety_state') == 'NORMAL'
                                and gate.get('movement_block_reasons') == ['GATE_NOT_NORMAL:STALL_PENDING'])
        if ((gate.get('status') != 'NORMAL' or gate.get('movement_permitted') is not True)
                and not pending_continuation): return None
        if gate.get('fault_latched') is not False or gate.get('cmd_blocked') is not False: return None
        if 'fault_epoch_pending' in gate and (type(gate['fault_epoch_pending']) is not int or gate['fault_epoch_pending'] != 0):
            return None
        if 'safety_state' in gate and gate['safety_state'] != 'NORMAL': return None
        if gate.get('r7_invalid') is True: return None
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
        sim_proof = sim_r7_report_valid(agent, gate, goals, getattr(self.cfg, 'sim_nav_evidence_actions', ()))
        if goals.get('source') == 'SIM_ONLY_GATE_R7' and not sim_proof: return None
        if pending_continuation:
            active = execution.get('active')
            if not sim_proof or not isinstance(active, dict) or active.get('goal_handle_available') is not True: return None
            cmd = self.db.one('SELECT * FROM commands WHERE robot_id=? AND command_id=? AND mission_id=?',
                              (robot_id, active.get('command_id'), active.get('mission_id')))
            observed = self.db.one('SELECT v FROM meta WHERE k=?', ('observed_goal_uuid:' + str(active.get('command_id')),))
            if (not cmd or cmd['type'] != 'navigate_to_pose' or cmd['status'] not in ('ACCEPTED', 'EXECUTING')
                    or cmd['owner_boot_id'] != agent['boot_id'] or not observed
                    or observed['v'] != active.get('goal_uuid')
                    or goals.get('active_goal_uuids') != [observed['v']]): return None
        if goals.get('known') is not True or (goals.get('received_status_array') is not True and not sim_proof) or type(goals.get('active_count')) is not int or goals['active_count'] < 0:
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


def sim_r7_report_valid(agent, gate, goals, required_actions):
    """Explicit server-local SIM_ONLY opt-in; never usable by real Agent reports."""
    if (not required_actions or agent.get('mode') != 'sim' or agent.get('simulated') is not True
            or goals.get('source') != 'SIM_ONLY_GATE_R7'
            or gate.get('contract_version') != 'gate-status/1.2-sim'
            or gate.get('trust') != 'UNAUTHENTICATED_SIM_ONLY'
            or gate.get('single_publisher_graph') is not True
            or gate.get('contract_met') is not True or gate.get('rx_fresh') is not True
            or gate.get('source_fresh') is not True or gate.get('boot_changed') is not False
            or gate.get('r7_invalid') is not False or gate.get('safety_state') != 'NORMAL'
            or type(gate.get('status_seq')) is not int or not 0 < gate['status_seq'] < 2**64):
        return False
    ev = gate.get('nav_evidence')
    if not isinstance(ev, dict) or ev != goals.get('gate_nav_evidence'):
        return False
    servers, ids = ev.get('servers'), ev.get('active_uuids')
    if (type(ev.get('scope_version')) is not int or ev['scope_version'] != 1 or ev.get('observed') is not True
            or not isinstance(servers, dict) or not set(required_actions).issubset(servers)
            or not isinstance(ids, list) or len(ids) > 64
            or any(not isinstance(u, str) or len(u) != 32 or any(c not in '0123456789abcdef' for c in u) for u in ids)
            or len(ids) != len(set(ids))):
        return False
    verdicts = []
    for name, rec in servers.items():
        if (not valid_id(name) or not isinstance(rec, dict) or not valid_id(rec.get('writer_gid'))
                or len(rec['writer_gid']) != 16 or any(c not in '0123456789abcdef' for c in rec['writer_gid'])
                or rec.get('verdict') not in ('IDLE_PROVEN_EL', 'IDLE_PROVEN_ES', 'ACTIVE_GOALS')):
            return False
        verdicts.append(rec['verdict'])
    idle = all(v != 'ACTIVE_GOALS' for v in verdicts)
    return (type(ev.get('all_idle_proven')) is bool and ev['all_idle_proven'] == idle
            and bool(ids) != idle and type(goals.get('active_count')) is int
            and goals['active_count'] == len(ids) and goals.get('active_goal_uuids') == ids
            and type(goals.get('publishers')) is int and goals['publishers'] == 1 and not goals.get('foreign_active_goal_uuids'))
