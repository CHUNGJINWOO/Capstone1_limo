#!/usr/bin/env python3
"""브라우저 흐름 시험용: 실제 Fleet HTTP 서버 + 프로세스 안의 모의 Agent·게이트. ROS·로봇·외부 네트워크 없음.

사용(빈 네트워크 공간 안에서만): e2e_server.py <fleet_control> <데이터 폴더> <포트>
stdin 한 줄 = JSON 지시({"gate": {...}} | {"central": {...}} | {"map": n}). stdout 한 줄 = JSON 사건(token 값은 출력하지 않는다).
모의 게이트는 요청을 곧바로 반영한다. 따라서 여기의 PASS는 화면·서버 계약의 근거이며 게이트·로봇 동작의 근거가 아니다.
"""
import base64
import json
import struct
import sys
import threading
import time
import zlib
from pathlib import Path

fc, data, port = Path(sys.argv[1]).resolve(), Path(sys.argv[2]), int(sys.argv[3])
sys.path.insert(0, str(fc / 'server'))
from fleet_server.__main__ import Cfg                       # noqa: E402
from fleet_server.auth import Auth, init_tokens             # noqa: E402
from fleet_server.db import DB                              # noqa: E402
from fleet_server.http_api import Servers                   # noqa: E402
from fleet_server.map_registry import MapRegistry           # noqa: E402
from fleet_server.service import Fleet                      # noqa: E402


def png(width=80, height=60, shade=255):
    def chunk(tag, body):
        return struct.pack('>I', len(body)) + tag + body + struct.pack('>I', zlib.crc32(tag + body) & 0xffffffff)
    rows = b''.join(b'\x00' + bytes(0 if x in (0, width - 1) or y in (0, height - 1) else shade for x in range(width)) for y in range(height))
    return b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0)) + chunk(b'IDAT', zlib.compress(rows)) + chunk(b'IEND', b'')


def say(**event):
    print(json.dumps(event, ensure_ascii=False), flush=True)


state_file = data / 'mock_state.json'
first = not (data / 'auth.json').exists()
if first:
    init_tokens(data, data / 'secrets', ['R'])
mock = json.loads(state_file.read_text()) if state_file.exists() else {
    'gate': {'state': 'IDLE', 'armed': True, 'arm_id': 'arm-1', 'mapping': 'IDLE', 'block_reasons': [], 'drive_authority': False, 'active': None},
    'central': {'connected': True, 'report_age_s': 0, 'central_session': 'cs-1', 'map_id': 'floor-a', 'map_version': 'v1', 'localization': 'CONFIRMED'},
    'map': 1, 'active': None}
lock = threading.Lock()
fleet = Fleet(DB(str(data / 'fleet.db')), Cfg(central_goal_gate=True))
reg = MapRegistry(str(data / 'map_registry.db'), str(data / 'map_store'))
server = Servers(fleet, Auth(data), ['127.0.0.1'], port, map_registry=reg, separate_surfaces=True)
threading.Thread(target=server.serve_forever, daemon=True).start()


def agent():
    boot, seq, sent_map, hello = 'a1', int(time.time()), None, False
    while True:
        with lock:
            execution = {'active': mock['active'], 'pending_cancel_ids': [], 'nav2_goals': {'known': True, 'publishers': 1, 'active_count': 1 if mock['active'] else 0}}
            state = {'mode': 'simulation', 'simulated': True, 'execution': execution,
                     'distributed': {'edge': {'connected': True, 'report_age_s': 0, 'session_id': 'es-1', 'boot_id': 'eb-1', 'epoch': 3, 'sensors': {}},
                                     'central': dict(mock['central'], goal_gate=dict(mock['gate']))}}
        try:
            if not hello:
                fleet.hello('R', {'boot_id': boot, 'protocol_version': 2, 'safety_contract_version': 1, 'mode': 'simulation', 'simulated': True})
                fleet.reconcile('R', boot, {}, execution)
                hello = True
            seq += 1
            reply = fleet.ingest_state('R', seq, state, boot)
            if mock['map'] != sent_map:
                sent_map = mock['map']
                meta = {'version': sent_map, 'width': 80, 'height': 60, 'resolution': 0.05, 'origin_x': -2.0, 'origin_y': -1.5, 'origin_yaw': 0.0, 'frame_id': 'map'}
                fleet.ingest_map('R', sent_map, meta, base64.b64encode(png(shade=255 - (sent_map - 1))).decode())
            for command in reply.get('commands', []):
                cid, kind, payload = command['command_id'], command['type'], command.get('payload') or {}
                with lock:
                    seen = mock.setdefault('seen', [])
                    if cid in seen:
                        continue
                    seen.append(cid)
                say(event='command', type=kind, op=payload.get('op'))
                if kind == 'navigate_to_pose':
                    mock['active'] = {'command_id': cid, 'mission_id': command.get('mission_id'), 'goal_handle_available': True}
                    mock['gate']['state'] = 'ACTIVE'
                    for status in ('ACCEPTED', 'EXECUTING'):
                        fleet.ack_command('R', cid, status, 'mock', agent_boot_id=boot)
                elif kind == 'cancel_mission':
                    nav = mock['active']
                    if nav:
                        fleet.ack_command('R', nav['command_id'], 'CANCELED', 'mock gate canceled', agent_boot_id=boot)
                    mock['active'], mock['gate']['state'] = None, 'IDLE'
                    fleet.ack_command('R', cid, 'SUCCEEDED', 'mock', agent_boot_id=boot)
                else:
                    op = payload['op']
                    changes = {'arm': {'armed': True}, 'disarm': {'armed': False}, 'mapping_start': {'mapping': 'RUNNING'},
                               'mapping_pause': {'mapping': 'PAUSED'}, 'mapping_resume': {'mapping': 'RUNNING'}, 'mapping_stop': {'mapping': 'STOPPED'}}
                    mock['gate'].update(changes.get(op, {}))
                    fleet.ack_command('R', cid, 'SUCCEEDED', 'mock gate state', agent_boot_id=boot)
            state_file.write_text(json.dumps(mock))
        except Exception as e:      # 모의 Agent의 오류는 기록하고 다시 시도한다(기준 후보와의 차이를 보기 위해).
            say(event='agent_error', error=str(e)[:200])
            if 'reconcil' in str(e) or 'unknown_robot' in str(e):
                hello = False
        time.sleep(0.4)


threading.Thread(target=agent, daemon=True).start()
say(event='ready')
for line in sys.stdin:
    order = json.loads(line)
    with lock:
        for key, value in order.items():
            if isinstance(value, dict):
                mock[key].update(value)
            else:
                mock[key] = value
    say(event='applied', order=order)
