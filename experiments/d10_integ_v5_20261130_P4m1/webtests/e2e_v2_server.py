#!/usr/bin/env python3
"""브라우저 흐름 시험 V2용: 실제 Fleet HTTP 서버·Map Registry + 프로세스 안의 모의 Agent·게이트·Central. ROS·로봇·외부 네트워크 없음.

사용(빈 네트워크 공간 안에서만): e2e_v2_server.py <fleet_control> <데이터 폴더> <포트> <방문객 포트> <방문객 안내 0|1>
stdin 한 줄 = JSON 지시, stdout 한 줄 = JSON 사건(token 값은 출력하지 않는다).
지시: {"gate": {...}} {"central": {...}} {"map": n} {"cancel_mode": "confirm|nothing|silent"} {"paused": true|false}
      {"apply": {"corrupt": false, "localized": true}}  선택된 저장 지도를 모의 Central이 '적용'하고 격자를 올린다
      {"evidence": "CANCELED"}  마지막 항법 명령의 게이트 종료 결과를 Agent 저널 보고에 싣는다(모의 증거)
모의 게이트·Agent는 AgentCore를 거치지 않는다. 여기의 PASS는 화면·서버 계약의 근거이며 게이트·로봇 동작의 근거가 아니다.
"""
import base64
import json
import struct
import sys
import threading
import time
import zlib
from pathlib import Path

fc, data = Path(sys.argv[1]).resolve(), Path(sys.argv[2])
port, visitor_port, guide = int(sys.argv[3]), int(sys.argv[4]), sys.argv[5] == '1'
sys.path.insert(0, str(fc / 'server'))
from fleet_server.__main__ import Cfg                       # noqa: E402
from fleet_server.auth import Auth, init_tokens             # noqa: E402
from fleet_server.db import DB                              # noqa: E402
from fleet_server.http_api import Servers                   # noqa: E402
from fleet_server.map_registry import MapRegistry, parse_pgm_p5   # noqa: E402
from fleet_server.service import Fleet                      # noqa: E402

W, H = 80, 60
YAML = b'image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [-2.0, -1.5, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'


def saved_pgm():
    rows = bytes(0 if x in (0, W - 1) or y in (0, H - 1) or (x == 20 and y < 30) else 254 for y in range(H) for x in range(W))
    return b'P5\n%d %d\n255\n' % (W, H) + rows


def png(pixels):
    def chunk(tag, body):
        return struct.pack('>I', len(body)) + tag + body + struct.pack('>I', zlib.crc32(tag + body) & 0xffffffff)
    rows = b''.join(b'\x00' + pixels[y * W:(y + 1) * W] for y in range(H))
    return b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', W, H, 8, 0, 0, 0, 0)) + chunk(b'IDAT', zlib.compress(rows)) + chunk(b'IEND', b'')


def live_picture(shade):
    return png(bytes(0 if x in (0, W - 1) or y in (0, H - 1) else shade for y in range(H) for x in range(W)))


out_lock = threading.Lock()


def say(**event):
    with out_lock:
        print(json.dumps(event, ensure_ascii=False), flush=True)


data.mkdir(parents=True, exist_ok=True)
state_file = data / 'mock_state.json'
if not (data / 'auth.json').exists():
    init_tokens(data, data / 'secrets', ['R'])
reg = MapRegistry(str(data / 'map_registry.db'), str(data / 'map_store'))
if state_file.exists():
    mock = json.loads(state_file.read_text())
else:
    reg.create_facility('fac', 'Campus', actor='e2e'); reg.create_building('bld', 'fac', 'H', actor='e2e')
    reg.create_floor('fl1', 'bld', '1F', actor='e2e'); reg.create_area('ar1', 'fl1', 'Lobby', actor='e2e')
    mv = reg.register_map_bundle(floor_id='fl1', label='e2e', yaml_bytes=YAML, pgm_bytes=saved_pgm(), actor='e2e', actor_role='operator')['map_version']
    reg.verify_map_version(mv['map_version_id'], status='VERIFIED', evidence={'method': 'e2e mock'}, actor='e2e', actor_role='admin', reason='e2e mock')
    mock = {'gate': {'state': 'IDLE', 'armed': True, 'arm_id': 'arm-1', 'mapping': 'IDLE', 'block_reasons': [], 'drive_authority': False, 'active': None},
            'central': {'connected': True, 'report_age_s': 0, 'central_session': 'cs-1', 'map_id': 'floor-a', 'map_version': 'v1', 'localization': 'CONFIRMED'},
            'map': 1, 'active': None, 'map_version_id': mv['map_version_id'], 'cancel_mode': 'confirm', 'paused': False, 'terminals': [],
            'seen': [], 'upload': 100, 'arm_n': 1, 'last_nav': None}
lock = threading.RLock()
fleet = Fleet(DB(str(data / 'fleet.db')), Cfg(central_goal_gate=True, distributed_visitor_guide=guide))
fleet.map_registry = reg
server = Servers(fleet, Auth(data), ['127.0.0.1'], port, map_registry=reg, visitor_port=visitor_port, separate_surfaces=True)
threading.Thread(target=server.serve_forever, daemon=True).start()
say(event='map', map_version_id=mock['map_version_id'])
BOOT = 'a1'
pause_done = []                      # (완료 시각, 명령 ID, 목표 맵핑 상태)


def upload(picture, extra=None):
    mock['upload'] += 1
    meta = {'version': mock['upload'], 'width': W, 'height': H, 'resolution': 0.05, 'origin_x': -2.0, 'origin_y': -1.5, 'origin_yaw': 0.0,
            'frame_id': 'map', **(extra or {})}
    fleet.ingest_map('R', mock['upload'], meta, base64.b64encode(picture).decode())


def handle(command):
    cid, kind, payload = command['command_id'], command['type'], command.get('payload') or {}
    ack = lambda cid_, status, detail='mock': fleet.ack_command('R', cid_, status, detail, agent_boot_id=BOOT)
    say(event='command', type=kind, op=payload.get('op'))
    if kind == 'navigate_to_pose':
        mock['active'] = {'command_id': cid, 'mission_id': command.get('mission_id'), 'goal_handle_available': True}
        mock['last_nav'] = dict(mock['active'])
        mock['gate']['state'] = 'ACTIVE'
        ack(cid, 'ACCEPTED'); ack(cid, 'EXECUTING')
    elif kind == 'cancel_mission':
        nav = mock['active']
        if mock['cancel_mode'] == 'nothing' or (mock['cancel_mode'] == 'confirm' and nav is None):
            ack(cid, 'REJECTED', 'NOTHING_TO_CANCEL: no tracked goal for this mission')
        elif mock['cancel_mode'] == 'silent':
            ack(cid, 'ACCEPTED', 'cancel requested; no terminal result')
        else:
            ack(nav['command_id'], 'CANCELED', 'mock gate canceled')
            mock['active'], mock['gate']['state'] = None, 'IDLE'
            ack(cid, 'SUCCEEDED')
    else:
        op, gate = payload['op'], mock['gate']
        if op == 'arm':
            mock['arm_n'] += 1; gate.update(armed=True, arm_id=f"arm-{mock['arm_n']}")
        elif op == 'disarm':
            gate.update(armed=False, arm_id=None)
        elif op in ('mapping_start', 'mapping_resume'):
            gate['mapping'] = 'RUNNING'
        elif op in ('mapping_pause', 'mapping_stop'):
            if op == 'mapping_pause' or gate['mapping'] not in ('IDLE', 'STOPPED'):
                final = 'PAUSED' if op == 'mapping_pause' else 'STOPPED'
                gate['mapping'] = 'PAUSE_REQUESTED' if op == 'mapping_pause' else 'STOP_REQUESTED'
                ack(cid, 'ACCEPTED', 'waiting for stationary evidence')
                pause_done.append((time.monotonic() + 3.0, cid, final))        # 정지 증거가 늦게 오는 상황
                return
            gate['mapping'] = 'STOPPED'
        elif op == 'save' and gate['mapping'] not in ('IDLE', 'STOPPED', 'PAUSED'):
            ack(cid, 'FAILED', 'MAPPING_NOT_PAUSED'); return
        ack(cid, 'SUCCEEDED', 'mock gate state')


def agent():
    seq, sent_map, hello = int(time.time()), None, False
    while True:
        time.sleep(0.4)
        with lock:
            if mock['paused']:
                hello = False
                continue
            try:
                execution = {'active': mock['active'], 'pending_cancel_ids': [], 'journal_terminals': mock['terminals'],
                             'nav2_goals': {'known': True, 'publishers': 1, 'active_count': 1 if mock['active'] else 0}}
                state = {'mode': 'simulation', 'simulated': True, 'execution': execution,
                         'distributed': {'edge': {'connected': True, 'report_age_s': 0, 'session_id': 'es-1', 'boot_id': 'eb-1', 'epoch': 3, 'sensors': {}},
                                         'central': dict(mock['central'], goal_gate=dict(mock['gate']))}}
                if not hello:
                    fleet.hello('R', {'boot_id': BOOT, 'protocol_version': 2, 'safety_contract_version': 1, 'mode': 'simulation', 'simulated': True})
                    fleet.reconcile('R', BOOT, {}, execution)
                    hello = True
                seq += 1
                reply = fleet.ingest_state('R', seq, state, BOOT)
                if mock['map'] != sent_map:
                    sent_map = mock['map']
                    if sent_map is not None and not fleet.central_map_selection('R'):
                        upload(live_picture(255 - (sent_map % 3)))
                for done in list(pause_done):
                    if time.monotonic() >= done[0]:
                        pause_done.remove(done)
                        mock['gate']['mapping'] = done[2]
                        fleet.ack_command('R', done[1], 'SUCCEEDED', 'mapping ' + done[2], agent_boot_id=BOOT)
                for command in reply.get('commands', []):
                    if command['command_id'] not in mock['seen']:
                        mock['seen'].append(command['command_id'])
                        handle(command)
                state_file.write_text(json.dumps(mock))
            except Exception as e:
                say(event='agent_error', error=str(e)[:200])
                if 'reconcil' in str(e) or 'unknown_robot' in str(e) or 'session' in str(e):
                    hello = False


def apply_saved(options):
    rec = fleet.central_map_selection('R')
    if not rec:
        say(event='apply_error', error='no selection'); return
    mock['central'].update(map_id=rec['central_map_id'], map_version=rec['central_map_version'],
                           localization='CONFIRMED' if options.get('localized', True) else 'UNCONFIRMED')
    cells = bytearray(parse_pgm_p5(reg.read_bundle_file(rec['map_version_id'], 'map.pgm'))['canonical_bytes'])
    if options.get('corrupt'):
        for x in range(30, 40):
            cells[30 * W + x] = 0
    upload(png(bytes(cells)), {'map_id': rec['central_map_id'], 'map_version': rec['central_map_version']})


threading.Thread(target=agent, daemon=True).start()
say(event='ready')
for line in sys.stdin:
    order = json.loads(line)
    with lock:
        for key, value in order.items():
            if key == 'apply':
                apply_saved(value)
            elif key == 'evidence':
                nav = mock['last_nav']
                mock['terminals'] = [] if not (nav and value) else [{'command_id': nav['command_id'], 'mission_id': nav['mission_id'],
                                                                     'terminal_status': value, 'terminal_source': 'central_gate_result'}]
                mock['active'], mock['gate']['state'] = None, 'IDLE'
            elif isinstance(value, dict):
                mock[key].update(value)
            else:
                mock[key] = value
        state_file.write_text(json.dumps(mock))
    say(event='applied', order=order)
