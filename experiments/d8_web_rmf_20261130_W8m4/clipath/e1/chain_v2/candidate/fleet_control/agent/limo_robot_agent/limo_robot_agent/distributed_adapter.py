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
import base64
import hashlib
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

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
# 서버 무응답 한도[s]: 기존 Agent의 disconnect_cancel_after_s(마지막 정상 상태 응답부터 3.0 s)와 같은 예산이다.
SERVER_SILENCE_CANCEL_S = 3.0
# 분산 Watchdog 하트비트에서 '서버와 연결이 건강하다'고 볼 마지막 정상 응답의 최대 나이[s]. 기본은 위의 기존 예산과 같다.
# 이 값이 서버 무응답 시 LIMO Watchdog가 정지하는 시점을 정한다. 더 짧게 하는 것은 안전 지연 결정이므로 환경변수로만 바꾼다.
SERVER_HEALTH_MAX_AGE_S = float(os.environ.get('D5_SERVER_HEALTH_MAX_S', '3.0'))
# Central 게이트 상태가 이 시간[s] 넘게 없거나 Central 세션이 바뀌면, 추적 중인 목표의 실제 결과를 알 수 없다 →
# RECONCILIATION_REQUIRED로 끝낸다(서버에 '실행 중'으로 남지 않게). 값은 서버 침묵 예산과 같은 3.0 s.
CENTRAL_SILENCE_S = 3.0
MAPPING_DONE = {'mapping_start': 'RUNNING', 'mapping_resume': 'RUNNING', 'mapping_pause': 'PAUSED', 'mapping_stop': 'STOPPED'}
OP_TIMEOUT_S = 25.0
SAVE_UPLOAD_TIMEOUT_S = 20.0        # 게이트 저장 확인 뒤 등록에 쓰는 시간(서버 화면의 대기 40 s 안)
SAVE_FILE_LIMIT = 40 * 1024 * 1024


CLOCK_REPORT_MAX_AGE_S = 1.0     # [D17] Edge 상태 표본이 이보다 오래되면 시계 세대를 '모름'으로 둔다


def clock_authority(edge, age_s):
    """[D17] /d5/edge/state의 시계 복구 상태 → 서버로 보낼 (시계 감시 세션, 복구 시도 횟수). 없거나 낡으면 None.

    값을 채워 넣지 않는다: 기능이 있는데 값이 없으면 None으로 보내고, 서버가 '모름'으로 차단한다."""
    if edge is None or age_s is None or age_s > CLOCK_REPORT_MAX_AGE_S:
        return None
    adapter = edge.get('adapter') if isinstance(edge, dict) else None
    sync = adapter.get('clock_sync') if isinstance(adapter, dict) else None
    recover = sync.get('recover') if isinstance(sync, dict) else None
    if not isinstance(recover, dict) or type(recover.get('enabled')) is not bool:
        return None
    beat = sync.get('hb') if isinstance(sync.get('hb'), dict) else {}
    session, attempts, state = beat.get('central_session_id'), recover.get('attempts'), recover.get('state')
    return {'enabled': recover['enabled'],
            'session': session[:64] if isinstance(session, str) and session else None,
            'attempts': attempts if type(attempts) is int and attempts >= 0 else None,
            'state': state[:32] if isinstance(state, str) else None}


def op_rejection(item, ev):
    """[D8] 게이트 사건이 **이 운영 요청**의 거부·실패면 사유 코드, 아니면 None.

    앞의 구현은 종류만 보아, 다른 요청의 거부(예: RESUME 거부)가 대기 중인 PAUSE·STOP을 실패로 만들 수 있었다."""
    op, kind = item['op'], ev.get('type')
    if op.startswith('mapping_'):
        mine = kind == 'mapping_rejected' and ev.get('op') == op.split('_', 1)[1]
    elif op in ('arm', 'confirm_localization', 'save'):
        mine = kind == {'arm': 'arm_rejected', 'confirm_localization': 'localization_rejected', 'save': 'save_rejected'}[op]
    else:
        mine = False
    return str(ev.get('code') or kind) if mine else None


def read_saved_map(path, reported):
    """[D8] 게이트가 보고한 저장 경로의 YAML·PGM을 읽고 보고한 해시와 대조한다. 실패는 예외(등록하지 않음)."""
    out, total = {}, 0
    for ext in ('yaml', 'pgm'):
        f = Path(str(path) + '.' + ext)
        want = (reported or {}).get(f.name)
        if f.is_symlink() or not f.is_file():
            raise ValueError('FILES_NOT_READABLE:' + f.name)
        total += f.stat().st_size
        if total > SAVE_FILE_LIMIT:
            raise ValueError('TOO_LARGE')
        data = f.read_bytes()
        if not isinstance(want, str) or hashlib.sha256(data).hexdigest() != want:
            raise ValueError('HASH_MISMATCH:' + f.name)
        out[ext] = (data, want)
    return out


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
        self.agent_thread = None            # AgentCore의 서버 통신 스레드(살아 있어야 건강)
        self.last_tick = time.monotonic()
        self.hb_pub = self.create_publisher(String, '/d5/fleet/heartbeat', 1)
        self.motion_watchdog = None         # Watchdog 상태는 Central로 올라오지 않는다(속도 제한 '적용 확인'은 미연결)
        self.speed_link = None
        self.create_timer(0.1, self.heartbeat, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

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
            # 나이가 숫자이고 0 이상 0.5 s 미만일 때만 연결(NaN·±Infinity·음수·문자열·불리언·없음은 끊김). 게이트의 시한 0.5 s와 같다.
            # `or`로 기본값을 주면 가장 신선한 0.0이 '끊김'이 된다.
            hb_age = binder.get('edge_heartbeat_age_s')
            bundle['edge'] = {'connected': e.get('link_connected') is True and type(hb_age) in (int, float) and 0 <= hb_age < 0.5,
                              'report_age_s': round(max(e_age, c_age), 3), 'session_id': es[0], 'boot_id': c.get('edge_boot_id'),
                              'epoch': es[1], 'safety_gate': (e.get('safety') or {}).get('state') or 'NOT_CONNECTED',
                              'watchdog': 'NOT_CONNECTED',
                              'codec': 'zstd3' if sensors.get('depth') else None, 'sensors': sensors,
                              'block_reasons': [binder['edge_reason']] if binder.get('edge_state') in ('TIMEOUT_STOPPED', 'FAULT_LATCHED') else []}
        if g is not None and c is not None:
            m = g.get('map') or {}
            loc = g.get('localization') or {}
            bundle['central'] = {'connected': True, 'report_age_s': round(max(g_age, c_age), 3), 'central_session': g.get('central_session'),
                                 # [D8] live는 불리언일 때만 해석한다. 'false' 같은 값이 실시간 지도로 읽히지 않게 한다.
                                 'slam': {True: 'LIVE', False: 'SAVED_MAP'}.get(m['live']) if type(m.get('live')) is bool else None,
                                 'amcl': loc.get('reason'),
                                 'nav2': g.get('state'), 'frontier': g.get('mapping'), 'map_id': m.get('map_id'),
                                 'map_version': m.get('map_version'), 'localization': 'CONFIRMED' if loc.get('ok') else 'UNCONFIRMED',
                                 # safety_profile: 게이트(SP1)가 낸 항목별 안전 증거 판정. 화면 표시와 서버의 추가 거부에만 쓴다.
                                 'goal_gate': {k: g.get(k) for k in ('state', 'armed', 'arm_id', 'mapping', 'block_reasons',
                                                                     'drive_authority', 'active', 'last_reject', 'last_invalidation',
                                                                     'clock_authority_api', 'safety_profile', 'map_permit_api', 'map_permit')}}
        with self.lock:
            a = self.active
            active = None if a is None else {'mission_id': a['mission_id'], 'command_id': a['command_id'], 'goal_uuid': None,
                                             'goal_handle_available': True}
        clock = clock_authority(e, e_age)
        if clock is not None and 'central' in bundle:
            bundle['central']['clock_authority'] = clock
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
                           'central_session': ctx.get('central_session'),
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
        if op == 'arm' and p.get('map_permit') is not None:
            msg['map_permit'] = p.get('map_permit')   # 서버가 만든 저장 지도 허가를 바꾸지 않고 게이트에 전달
        if op == 'arm' and p.get('authority') is not None:
            msg['authority'] = p.get('authority')     # [D17] 서버가 찍은 권한 세대를 바꾸지 않고 게이트에 전달
        if op.startswith('mapping_'):
            msg = {'op': 'mapping', 'action': op.split('_', 1)[1]}
        elif op == 'save':
            msg = {'op': 'save', 'name': p.get('name')}
        elif op == 'confirm_localization':
            msg = {'op': op, 'map_id': p.get('map_id')}
        with self.lock:
            self.ops.append({'op': op, 'ack': ack, 'since': time.monotonic(), 'events': len(self.events),
                             'name': p.get('name'), 'command_id': cmd.get('command_id'),
                             'registry_target': p.get('registry_target') if op == 'save' else None})
        self.op_pub.publish(String(data=json.dumps(msg)))
        ack('ACCEPTED', 'sent to Central gate; waiting for state evidence')

    # ---- [D8] 저장 지도 등록 ----
    def _start_save_upload(self, item, ev):
        """rclpy 타이머를 막지 않게 별도 스레드에서 읽고 올린다. 결과 (done, failed)는 다음 tick이 읽는다."""
        path = str(ev.get('path'))
        item['upload'] = upload = {'since': time.monotonic(), 'result': None, 'path': path}

        def work():
            try:
                files = read_saved_map(path, ev.get('files'))
                body = {'robot_id': self.core.robot_id, 'agent_boot_id': self.core.boot_id, 'command_id': item['command_id'],
                        'gate_sha256': {k + '_sha256': v[1] for k, v in files.items()}, 'grid_hash': ev.get('grid_hash'),
                        **{k + '_b64': base64.b64encode(v[0]).decode('ascii') for k, v in files.items()}}
                res = self.core.http.post('/agent/distributed-save', body, timeout=SAVE_UPLOAD_TIMEOUT_S - 2)
                upload['result'] = ('saved %s · registered %s (UNVERIFIED · 지도 이미지만, 복구 불가)' % (path, res['map_version_id']), None)
            except Exception as exc:                       # noqa: BLE001 — 저장은 됐고 등록만 실패했음을 구분해 올린다
                upload['result'] = (None, ('SAVED_NOT_REGISTERED: %s; files %s' % (exc, path))[:300])
        threading.Thread(target=work, daemon=True).start()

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
                status = TERMINAL_MAP[outcome]
                if status in ('SUCCEEDED', 'CANCELED', 'FAILED'):
                    self.record_gate_terminal(a['command_id'], status)
                self._finish(status, '%s%s' % (outcome, ':' + code if code else ''))

    def _finish(self, status, detail):
        a, self.active = self.active, None
        self.pending_request = None
        if a is None:
            return
        a['ack'](status, detail)
        for ack in self.cancel_acks:
            ack('SUCCEEDED' if status == 'CANCELED' else 'FAILED', 'goal terminal: ' + detail)
        self.cancel_acks = []

    def heartbeat(self):
        """LIMO Motion Watchdog에 전달될 Agent 하트비트. 건강 = 서버 통신이 최근에 정상이고, 목표를 추적 중이면 그 Lease가 살아 있음.
        프로세스나 executor가 멈추면 발행 자체가 끊긴다(브리지·중계는 낡은 것을 반복하지 않는다)."""
        core, reason = self.core, None
        if core is None or self.agent_thread is None or not self.agent_thread.is_alive():
            reason = 'AGENT_CORE_NOT_RUNNING'
        elif not core.is_execution_allowed(max_age_s=SERVER_HEALTH_MAX_AGE_S):
            reason = 'SERVER_SESSION_NOT_HEALTHY'
        else:
            a = self.active
            if a is not None:
                lease = core.lease or {}
                if lease.get('epoch') != a.get('lease_epoch') or lease.get('expires_at', 0) <= time.time():
                    reason = 'LEASE_LOST'
        self.hb_pub.publish(String(data=json.dumps({
            'boot_id': getattr(core, 'boot_id', None), 'healthy': reason is None, 'reason': reason,
            'tasks_age_s': round(time.monotonic() - self.last_tick, 3)})))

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
        """결과를 놓친 불확실 명령(재시작·게이트 침묵 등)의 종료 증거만 모은다. 해제는 운영자 복구 뒤 AgentCore가 한다."""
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
        now = self.last_tick = time.monotonic()
        if self.core is not None:                       # 저널이 있어야 증거를 남길 수 있다
            g_age, gate_now = self.sample('gate')
            if gate_now is not None and g_age < 2.0:
                self.collect_gate_evidence(gate_now)
        with self.lock:
            a = self.active
            core = self.core
            # 연결 거부는 곧바로 connected=False가 되어 keepalive가 멈춘다. 그러나 '응답하지 않는' 서버(프로세스 정지·망 중단)는
            # HTTP 시간초과(4 s)까지 connected=True로 남아 keepalive가 계속 나갔다(s27 측정). 그 경로는 마지막 정상 응답의 나이로 판정해
            # keepalive를 멈추고 취소를 한 번 직접 요청한다. 취소한 목표는 서버가 돌아와도 다시 살리지 않는다.
            silent = (core is not None and core.last_state_ok_mono is not None
                      and now - core.last_state_ok_mono > SERVER_SILENCE_CANCEL_S)
            if a is not None and silent and not a.get('silence_canceled'):
                a['silence_canceled'] = True
                if self.pending_request is not None:          # 게이트에 아직 보내지 않은 요청은 보내지 않고 끝낸다
                    self._finish('CANCELED', 'fleet server silent before request')
                    a = None
                else:
                    self.cancel_pub.publish(String(data=json.dumps({'request_id': a['command_id']})))
            if a is not None and core is not None and core.connected and not a.get('silence_canceled'):
                self.ka_count += 1
                if self.ka_count % 3 == 0 or self.pending_request is not None:
                    lease = core.lease or {}
                    epoch = lease.get('epoch') if lease.get('expires_at', 0) > time.time() else None
                    self.ka_pub.publish(String(data=json.dumps({'owner_id': self.owner, 'lease_epoch': epoch})))
            if self.pending_request is not None and now >= self.pending_request[0]:
                request, self.pending_request = self.pending_request[1], None
                self.req_pub.publish(String(data=json.dumps(request)))
            g_age, g = self.sample('gate')          # (마지막 수신 후 경과 시간[s], 내용). 수신한 적이 없으면 (None, None)
            a = self.active
            if a is not None:
                changed = g is not None and a.get('central_session') and g.get('central_session') not in (None, a['central_session'])
                silent_central = g_age is None or g_age > CENTRAL_SILENCE_S
                if changed or silent_central:
                    self._finish('RECONCILIATION_REQUIRED', 'central session changed' if changed else
                                 'central gate silent %s s; goal outcome unknown' % ('?' if g_age is None else '%.1f' % g_age))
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
                    failed = op_rejection(item, ev) or failed
                    if (op == 'save' and ev.get('type') == 'save_result'
                            and Path(str(ev.get('path'))).name == item.get('name')):
                        if not ev.get('ok'):
                            failed = 'SAVE_FAILED'
                        elif not item.get('registry_target'):
                            done = 'saved %s · Registry 미등록(층 미지정)' % ev.get('path')
                        elif 'upload' not in item:
                            self._start_save_upload(item, ev)
                upload = item.get('upload')
                if upload is not None:
                    if upload['result'] is not None:
                        done, failed = upload['result']
                    elif now - upload['since'] > SAVE_UPLOAD_TIMEOUT_S:
                        done, failed = None, 'SAVED_REGISTRATION_UNCONFIRMED: no server answer; check the map list; files %s' % upload['path']
                if done:
                    item['ack']('SUCCEEDED', done)
                    self.ops.remove(item)
                elif failed or (upload is None and now - item['since'] > OP_TIMEOUT_S):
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
    node.agent_thread = thread
    if os.environ.get('D5_SPEED_LINK', '1') == '1':
        # 기존 Agent의 Watchdog 속도 제한 동기를 그대로 쓴다(서버 요청이 없으면 정적 상한만; 상한은 낮추기만 한다).
        from .speed_limits import SpeedLimiter
        from .watchdog_speed_link import WatchdogSpeedLink
        node.speed_link = WatchdogSpeedLink(node, core, SpeedLimiter(os.path.join(a.state_dir, 'speed_limits.json')))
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
