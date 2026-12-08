"""D5 분산 구성용 Robot Agent 연결부 — 기존 AgentCore(HTTP·멱등 저널·ACK)를 그대로 쓰고, ros_adapter 대신 Central 게이트에 연결한다.

Central(노트북)의 로컬 도메인에서 실행한다. 이 Agent는 Nav2·속도·모터 토픽을 만들지 않는다. 하는 일:
  * 상태: D3(/d3/central/state)·Edge(/d5/edge/state)·게이트(/d5/gate/status) 표본을 state.distributed로 옮긴다. 각 표본의 나이를 함께
    보내고, 받지 못한 항목은 만들지 않는다(서버가 오래된 보고를 STALE로 판정).
  * 임무: 서버 명령의 distributed_context를 게이트 요청으로 바꾼다. 게이트 결과만 ACK로 올린다(HTTP 접수 ≠ 목표 수락 ≠ 완료).
  * Lease: 서버 응답의 현재 Lease epoch로 keepalive를 보낸다. 서버 연결이 끊기면 keepalive를 멈춰 게이트가 목표를 취소하게 한다.
  * 운영: arm·disarm·맵핑·저장·위치 확정을 게이트에 전달하고 실제 상태 변화가 확인되면 SUCCEEDED(접수만으로는 ACCEPTED).
실행: python3 -m limo_robot_agent.distributed_adapter --server URL --token-file F --robot-id ID --state-dir DIR
"""
import argparse
import json
import math
import sys
import threading
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .core import AgentCore
from .pngmap import grid_png, grid_stats

TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
TERMINAL_MAP = {'SUCCEEDED': 'SUCCEEDED', 'CANCELED': 'CANCELED', 'ABORTED': 'FAILED', 'REJECTED': 'REJECTED',
                'INVALIDATED': 'CANCELED', 'CANCEL_UNCONFIRMED': 'RECONCILIATION_REQUIRED'}
MAPPING_DONE = {'mapping_start': 'RUNNING', 'mapping_resume': 'RUNNING', 'mapping_pause': 'PAUSED', 'mapping_stop': 'STOPPED'}


class DistributedAgent(Node):
    def __init__(self, robot_id, log_path=''):
        super().__init__('d5_fleet_agent')
        self.robot_id = robot_id
        self.owner = 'fleet:' + robot_id
        self.core = None
        self.lock = threading.RLock()
        self.samples = {}                   # 이름 → (수신 단조 시각, dict)
        self.events = []
        self.active = None
        self.cancel_acks = []
        self.ops = []
        self.pending_request = None
        self.map = None
        self.map_hash = None
        self.map_version = 0
        self.create_subscription(String, '/d5/gate/status', lambda m: self.keep('gate', m), TL)
        self.create_subscription(String, '/d3/central/state', lambda m: self.keep('central', m), TL)
        self.create_subscription(String, '/d5/edge/state', lambda m: self.keep('edge', m), 1)
        self.create_subscription(String, '/d5/goal/result', self.on_result, 50)
        self.create_subscription(String, '/d5/gate/events', self.on_event, 50)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, TL)
        self.req_pub = self.create_publisher(String, '/d5/goal/request', 20)
        self.cancel_pub = self.create_publisher(String, '/d5/goal/cancel', 20)
        self.ka_pub = self.create_publisher(String, '/d5/goal/keepalive', 20)
        self.op_pub = self.create_publisher(String, '/d5/operator/request', 20)
        self.create_timer(0.1, self.tick)
        self.ka_count = 0

    # ---- 표본 ----
    def keep(self, name, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self.samples[name] = (time.monotonic(), d)

    def sample(self, name):
        with self.lock:
            s = self.samples.get(name)
        return (None, None) if s is None else (time.monotonic() - s[0], s[1])

    def on_map(self, m):
        self.map = m

    def map_fn(self, last_version):
        m = self.map
        if m is None:
            return None
        arr, stats, digest = grid_stats(m)
        # 지도 이름·버전은 게이트의 최신 보고에서 가져온다. 칸 내용이 같아도 이름이 바뀌면 다시 올려 서버의 지도 결속을 갱신한다.
        g_age, g = self.sample('gate')
        ident = (g or {}).get('map') if g_age is not None and g_age < 2.0 else None
        ident = ident if isinstance(ident, dict) and ident.get('map_id') and ident.get('map_version') else None
        key = (digest, None if ident is None else (ident['map_id'], ident['map_version']))
        if key != self.map_hash:
            self.map_hash, self.map_version = key, self.map_version + 1
        if self.map_version == last_version:
            return None
        q = m.info.origin.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        meta = {'version': self.map_version, 'width': m.info.width, 'height': m.info.height, 'resolution': m.info.resolution,
                'origin_x': m.info.origin.position.x, 'origin_y': m.info.origin.position.y, 'origin_yaw': yaw,
                'frame_id': m.header.frame_id, 'cell_encoding': 'png: free=255 occupied=0 unknown=128, row0=top(+y)', **stats}
        if ident is not None:
            meta.update(map_id=ident['map_id'], map_version=ident['map_version'])
        return self.map_version, meta, grid_png(arr)

    def snapshot(self):
        g_age, g = self.sample('gate')
        c_age, c = self.sample('central')
        e_age, e = self.sample('edge')
        bundle = {}
        if c is not None and e is not None:
            es = c.get('edge_session') or [None, None]
            ages = c.get('age_ms') or {}
            sensors = {name: {'age_s': ages[key] / 1000 + c_age} for name, key in (('lidar', 'scan'), ('depth', 'depth'))
                       if isinstance(ages.get(key), (int, float))}
            binder = e.get('binder') or {}
            bundle['edge'] = {'connected': e.get('link_connected') is True and (binder.get('edge_heartbeat_age_s') or 9) < 0.5,
                              'report_age_s': round(max(e_age, c_age), 3), 'session_id': es[0], 'boot_id': c.get('edge_boot_id'),
                              'epoch': es[1], 'safety_gate': (e.get('safety') or {}).get('state') or 'NOT_CONNECTED',
                              'watchdog': 'NOT_CONNECTED',
                              'codec': 'zstd3' if sensors.get('depth') else None, 'sensors': sensors,
                              'block_reasons': [binder['edge_reason']] if binder.get('edge_state') in ('TIMEOUT_STOPPED', 'FAULT_LATCHED') else []}
        if g is not None and c is not None:
            m = g.get('map') or {}
            loc = g.get('localization') or {}
            bundle['central'] = {'connected': True, 'report_age_s': round(max(g_age, c_age), 3), 'central_session': g.get('central_session'),
                                 'slam': 'LIVE' if m.get('live') else ('SAVED_MAP' if m else None), 'amcl': loc.get('reason'),
                                 'nav2': g.get('state'), 'frontier': g.get('mapping'), 'map_id': m.get('map_id'),
                                 'map_version': m.get('map_version'), 'localization': 'CONFIRMED' if loc.get('ok') else 'UNCONFIRMED',
                                 'goal_gate': {k: g.get(k) for k in ('state', 'armed', 'arm_id', 'mapping', 'block_reasons',
                                                                     'drive_authority', 'active', 'last_reject', 'last_invalidation')}}
        with self.lock:
            a = self.active
            active = None if a is None else {'mission_id': a['mission_id'], 'command_id': a['command_id'], 'goal_uuid': None,
                                             'goal_handle_available': True}
        pose = (g or {}).get('localization', {}).get('pose') if g else None
        state = {'mode': 'simulation', 'simulated': True, 'distributed': bundle,
                 'execution': {'active': active, 'pending_cancel_ids': [],
                               'nav2_goals': {'known': g is not None, 'publishers': 1 if g is not None else 0, 'active_count': 1 if active else 0}},
                 'nav2': {'status': (g or {}).get('state', 'UNKNOWN')}}
        if pose:
            state['pose'] = {'x': pose[0], 'y': pose[1], 'yaw': pose[2], 'frame_id': 'map', 'age_s': (g.get('localization') or {}).get('age_s')}
        return state

    # ---- AgentCore handler ----
    def start_navigate(self, cmd, ack):
        p = cmd.get('payload') or {}
        ctx, goal = p.get('distributed_context'), p.get('goal')
        if not isinstance(ctx, dict) or not isinstance(goal, dict):
            ack('REJECTED', 'distributed_context missing; this agent only executes Central-gated missions')
            return
        with self.lock:
            if self.active is not None:
                ack('REJECTED', 'agent already tracks an unfinished mission')
                return
            self.active = {'command_id': cmd['command_id'], 'mission_id': cmd.get('mission_id'), 'ack': ack,
                           'lease_epoch': ctx.get('lease_epoch'), 'accepted': False}
            ttl = max(0.1, min(30.0, float(cmd.get('expires_at', 0)) - time.time()))
            request = {'request_id': cmd['command_id'], 'source': ctx.get('source', 'operator'),
                       'pose': {'frame_id': 'map', 'x': goal['x'], 'y': goal['y'], 'yaw': goal.get('yaw_rad', 0.0)},
                       'map_id': ctx.get('map_id'), 'map_version': ctx.get('map_version'), 'central_session': ctx.get('central_session'),
                       'edge': {'boot_id': ctx.get('edge_boot'), 'session_id': ctx.get('edge_session'), 'epoch': ctx.get('edge_epoch')},
                       'ttl_s': ttl, 'owner_id': self.owner, 'lease_id': ctx.get('lease_id'), 'lease_epoch': ctx.get('lease_epoch')}
            # keepalive가 먼저 도착하도록 0.3 s 뒤에 요청을 보낸다(토픽 간 순서는 보장되지 않는다).
            self.pending_request = (time.monotonic() + 0.3, request)

    def cancel_mission(self, cmd, ack):
        mid = (cmd.get('payload') or {}).get('mission_id') or cmd.get('mission_id')
        with self.lock:
            a = self.active
            if a is None or a['mission_id'] != mid:
                ack('REJECTED', 'NOTHING_TO_CANCEL: no tracked goal for this mission')
                return
            self.cancel_acks.append(ack)
            ack('ACCEPTED', 'cancel requested at Central gate; terminal result pending')
            if self.pending_request is not None:
                self.pending_request = None
                self._finish('CANCELED', 'canceled before request')
                return
        self.cancel_pub.publish(String(data=json.dumps({'request_id': a['command_id']})))

    def distributed_command(self, cmd, ack):
        p = cmd.get('payload') or {}
        op = p.get('op')
        _, g = self.sample('gate')
        if g is None or p.get('central_session') != g.get('central_session'):
            ack('REJECTED', 'CENTRAL_SESSION_CHANGED')
            return
        msg = {'op': op, 'operator': p.get('operator'), 'central_session': p.get('central_session')}
        if op.startswith('mapping_'):
            msg = {'op': 'mapping', 'action': op.split('_', 1)[1]}
        elif op == 'save':
            msg = {'op': 'save', 'name': p.get('name')}
        elif op == 'confirm_localization':
            msg = {'op': op, 'map_id': p.get('map_id')}
        with self.lock:
            self.ops.append({'op': op, 'ack': ack, 'since': time.monotonic(), 'events': len(self.events)})
        self.op_pub.publish(String(data=json.dumps(msg)))
        ack('ACCEPTED', 'sent to Central gate; waiting for state evidence')

    # ---- 게이트 결과 ----
    def on_event(self, m):
        try:
            self.events.append(json.loads(m.data))
        except ValueError:
            pass

    def on_result(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            a = self.active
            if a is None or d.get('request_id') != a['command_id']:
                return
            outcome, code = d.get('outcome'), str(d.get('code', ''))[:160]
            if outcome == 'ACTIVE' and not a['accepted']:
                a['accepted'] = True
                a['ack']('ACCEPTED', 'Central gate validated goal')
                a['ack']('EXECUTING', 'goal active under Central gate')
            elif outcome in TERMINAL_MAP:
                self._finish(TERMINAL_MAP[outcome], '%s%s' % (outcome, ':' + code if code else ''))

    def _finish(self, status, detail):
        a, self.active = self.active, None
        self.pending_request = None
        if a is None:
            return
        a['ack'](status, detail)
        if status in ('SUCCEEDED', 'CANCELED', 'FAILED'):
            self.record_gate_terminal(a['command_id'], status)
        for ack in self.cancel_acks:
            ack('SUCCEEDED' if status == 'CANCELED' else 'FAILED', 'goal terminal: ' + detail)
        self.cancel_acks = []

    # ---- 종료 증거 ----
    def record_gate_terminal(self, command_id, status):
        """게이트가 낸 종료 결과를 저널에 남긴다. 저널 상태(status)는 여기서 바꾸지 않는다."""
        core = self.core
        if core is None:
            return
        try:
            core.record_command_meta(command_id, terminal_status=status, terminal_source='central_gate_result',
                                     terminal_agent_boot_id=core.boot_id)
        except Exception as e:      # 저널을 쓸 수 없으면 증거 없음으로 남긴다(fail-closed).
            core.log(f'gate terminal evidence not recorded for {command_id}: {e}')

    def collect_gate_evidence(self, gate_status):
        """결과를 놓친 불확실 명령(재시작 등)의 종료 증거만 모은다. 해제는 운영자 복구 뒤 AgentCore가 한다."""
        core = self.core
        if core is None:
            return
        with core.lock:
            open_ids = {cid for cid, rec in core.seen.items() if rec.get('status') == 'RECONCILIATION_REQUIRED'
                        and rec.get('type') == 'navigate_to_pose' and not rec.get('terminal_source')}
        for item in gate_status.get('recent_results') or []:
            if isinstance(item, dict) and item.get('request_id') in open_ids:
                status = TERMINAL_MAP.get(item.get('outcome'))
                if status in ('SUCCEEDED', 'CANCELED', 'FAILED'):
                    self.record_gate_terminal(item['request_id'], status)

    def tick(self):
        now = time.monotonic()
        g_age, gate_now = self.sample('gate')
        if gate_now is not None and g_age < 2.0:
            self.collect_gate_evidence(gate_now)
        with self.lock:
            a = self.active
            core = self.core
            if a is not None and core is not None and core.connected:
                self.ka_count += 1
                if self.ka_count % 3 == 0 or self.pending_request is not None:
                    lease = core.lease or {}
                    epoch = lease.get('epoch') if lease.get('expires_at', 0) > time.time() else None
                    self.ka_pub.publish(String(data=json.dumps({'owner_id': self.owner, 'lease_epoch': epoch})))
            if self.pending_request is not None and now >= self.pending_request[0]:
                request, self.pending_request = self.pending_request[1], None
                self.req_pub.publish(String(data=json.dumps(request)))
            _, g = self.sample('gate')
            for item in list(self.ops):
                op, new = item['op'], self.events[item['events']:]
                done = failed = None
                if g is not None:
                    if op == 'arm' and g.get('armed'):
                        done = 'armed ' + str(g.get('arm_id'))
                    elif op == 'disarm' and not g.get('armed'):
                        done = 'disarmed'
                    elif op in MAPPING_DONE and g.get('mapping') == MAPPING_DONE[op]:
                        done = 'mapping ' + g['mapping']
                    elif op == 'confirm_localization' and (g.get('localization') or {}).get('ok'):
                        done = 'localization confirmed'
                for ev in new:
                    if ev.get('type') in ('arm_rejected', 'mapping_rejected', 'localization_rejected', 'save_rejected'):
                        failed = ev.get('code')
                    if op == 'save' and ev.get('type') == 'save_result':
                        done = ('saved ' + str(ev.get('path'))) if ev.get('ok') else None
                        failed = None if ev.get('ok') else 'SAVE_FAILED'
                if done:
                    item['ack']('SUCCEEDED', done)
                    self.ops.remove(item)
                elif failed or now - item['since'] > 25:
                    item['ack']('FAILED', str(failed or 'NO_STATE_EVIDENCE_TIMEOUT'))
                    self.ops.remove(item)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--server', required=True)
    ap.add_argument('--token-file', required=True)
    ap.add_argument('--robot-id', required=True)
    ap.add_argument('--state-dir', required=True)
    a, ros_args = ap.parse_known_args(argv)
    token = open(a.token_file).read().strip()
    rclpy.init(args=ros_args)
    node = DistributedAgent(a.robot_id)
    info = {'agent_version': 'd5-distributed', 'mode': 'simulation', 'simulated': True, 'missions_enabled': True,
            'interlocks': ['central_goal_gate', 'edge_drive_approval', 'fleet_lease_keepalive']}
    core = AgentCore(a.robot_id, a.server, token, node.snapshot, node, info, a.state_dir, map_fn=node.map_fn, period_s=0.5,
                     log=lambda s: print('agent:', s, flush=True))
    node.core = core
    thread = threading.Thread(target=core.run, daemon=True)
    thread.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        core.stop()
        thread.join(timeout=3)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
