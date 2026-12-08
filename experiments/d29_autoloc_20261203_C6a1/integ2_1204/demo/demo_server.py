#!/usr/bin/env python3
"""[격리 시연·시험] 로봇 없이 통합 웹을 띄운다. 루프백(127.0.0.1)에만 바인드한다. 실차·실제 배포 DB에 접속하지 않는다.

- 지도·평면도: local-only 의 비공개 자료를 local_data/(Git 제외) 아래 새 폴더로 복사해 사용한다(원본은 읽기만).
- 로봇 'limo': 2026-12-03 실차 웹 녹화의 상태를 재생한다(표시 확인용, 명령은 전달되지 않는다).
- 로봇 'mockguide': 안내 요청 흐름만 흉내 내는 MOCK. 임무 상태를 이 스크립트가 바꾼다. 실제 주행 검증이 아니다.
- 시나리오는 <실행 폴더>/scenario 파일의 한 단어로 바꾼다: mapping | nav | mismatch | offline | gate

사용: demo_server.py <새 실행 이름> [--port 18650] [--gateway-port 18651] [--visitor-base-url URL] [--browser-test]
--browser-test: 이 격리 서버에서만 통하는 시험용 고정 로그인 'Bearer demo-browser-admin' 을 더한다(루프백 전용 시험값).
"""
import argparse
import base64
import json
import os
import shutil
import signal
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
APP = HERE.parent / 'app' / 'fleet_control'
ROOT = HERE.parents[3]                                     # [integ2] 사본 깊이에 맞춤
sys.path.insert(0, str(APP / 'server'))
sys.path.insert(0, str(APP / 'tools'))

import visitor_gateway                                   # noqa: E402
import visitor_publication                               # noqa: E402
from fleet_server import publication                      # noqa: E402
from fleet_server.__main__ import Cfg                     # noqa: E402
from fleet_server.auth import Auth, Principal, init_tokens  # noqa: E402
from fleet_server.db import DB                            # noqa: E402
from fleet_server.http_api import Servers                 # noqa: E402
from fleet_server.map_registry import MapRegistry         # noqa: E402
from fleet_server.service import Fleet                    # noqa: E402

SOURCE = ROOT / 'local-only/floorplans_20261202/integrated_3d/codex_takeover/data'
RECORD = ROOT / 'local_data/raw_results/limo_runs/20261203_field_dec3/web_record_134402'
OPERATOR = Principal('operator', 'operator')
ADMIN = Principal('admin', 'admin')


def pgm(w=80, h=80):
    px = bytearray([254]) * (w * h)
    for i in range(w):
        px[i] = px[(h - 1) * w + i] = 0
    for i in range(h):
        px[i * w] = px[i * w + w - 1] = 0
    return f'P5\n{w} {h}\n255\n'.encode() + bytes(px)


def prepare(data):
    """원본 자료를 새 폴더로 복사하고, 그 **사본에만** 시연용 공개 승인을 만든다(원본 catalog 는 바꾸지 않는다).

    승인: 캠퍼스(공식 안내도 그림 제외), H·MC·C관의 지상층. 지하·옥탑과 원본 SLAM 은 승인하지 않는다.
    """
    shutil.copytree(SOURCE, data)
    (data / 'floorplans' / publication.PUBLICATION_FILE).unlink(missing_ok=True)
    visitor_publication.change(data, 'campus', None, True, by='demo')
    for bid in ('h', 'mc', 'c'):
        visitor_publication.change(data, 'building', bid, True, by='demo')
    floors = visitor_publication.registry_floors(data)
    for fid, item in visitor_publication.catalog(data).items():
        if fid in floors and not publication.is_restricted(fid, floors[fid][1], item):
            visitor_publication.change(data, 'floor', fid, True, by='demo')


class TestAuth(Auth):
    def authenticate(self, header, ip='', agent_path=False):
        if header == 'Bearer demo-browser-admin' and ip == '127.0.0.1' and not agent_path:
            return Principal('operator', 'admin')
        return super().authenticate(header, ip, agent_path)


class Replay:
    """12-03 녹화에서 시나리오별 상태 한 줄을 골라 반복 보고한다."""

    def __init__(self, fleet):
        self.fleet = fleet
        rows = [json.loads(line) for line in open(RECORD / 'timeline.jsonl')]
        # 맵핑 중이면서 저장된 지도 그림의 크기가 그 시각 map_meta 와 같은 행만 쓴다(지도와 축척이 어긋나지 않게)
        best = None
        for row in rows:
            meta = row['robot'].get('map_meta') or {}
            if (row.get('mapping') or {}).get('state') != 'MAPPING' or not row.get('images') or not meta:
                continue
            data = (RECORD / 'images' / row['images'][0]).read_bytes()
            if (int.from_bytes(data[16:20], 'big'), int.from_bytes(data[20:24], 'big')) != (meta['width'], meta['height']):
                continue
            if best is None or meta.get('known_cells', 0) > best[0]['robot']['map_meta'].get('known_cells', 0):
                best = (row, data)
        self.row, self.png = best
        self.meta = dict(self.row['robot']['map_meta'])
        self.seq = 0
        self.boot = 'demo-replay-' + fleet.boot_id[:6]
        agent = dict(self.row['robot']['agent'], boot_id=self.boot, host='demo-replay')
        fleet.hello('limo', agent)
        fleet.robots['limo']['reconciled'] = True
        fleet.ingest_map('limo', 1, self.meta, base64.b64encode(self.png).decode())
        self.lease = fleet.lease_action('limo', OPERATOR, 'acquire', 300)

    def tick(self, scenario, saved):
        f = self.fleet
        if scenario == 'offline':
            return
        lease = f.lease_action('limo', OPERATOR, 'renew' if f.lease_view('limo') else 'acquire', 300)
        state = json.loads(json.dumps(self.row['robot']['state']))
        mapping = scenario in ('mapping', 'gate')
        if scenario in ('nav', 'mismatch'):          # 저장 지도 NAV 화면 확인용 합성값(MOCK)
            state.update(map_version_id=saved['map_version_id'], map_verified=True, localization_status='CONFIRMED',
                         localization_map_version_id=saved['map_version_id'] if scenario == 'nav' else 'mapver_demo_other', mapping_worker=None)
        if scenario == 'gate':                       # 실제 차단 표시가 남는지 확인
            state['safety_gate'] = dict(state['safety_gate'], status='FAULT', state='FAULT', boot_id='demo-gate', fault_epoch=1, fault_latched=True,
                                        cmd_blocked=True, age_s=0.1, rx_age_s=0.1, rx_fresh=True, source_age_s=0.1, source_fresh=True,
                                        contract_met=True, missing_fields=[])
        self.seq += 1
        f.ingest_state('limo', self.seq, state, self.boot)
        f.robots['limo']['reconciled'] = True
        session = dict(self.row['mapping'], state='MAPPING' if mapping else 'STOPPED', boot=self.boot, server_boot=f.boot_id,
                       owner='operator', epoch=lease.get('epoch'), detail='12-03 녹화 재생(시연)')
        f.db.x('INSERT OR REPLACE INTO operation_sessions(robot_id,kind,body) VALUES(?,?,?)', ('limo', 'mapping', json.dumps(session)))


class MockGuide:
    def __init__(self, fleet, reg):
        self.fleet, rid = fleet, 'mockguide'
        floor = 'mc_f1'
        self.area = 'demo_area'
        reg.create_area(self.area, floor, '시연 구역(MOCK)', actor='demo')
        mv = reg.register_map_bundle(floor_id=floor, label='DEMO-synthetic-not-measured', yaml_bytes=(
            b'image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [-2.0, -2.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'),
            pgm_bytes=pgm(), actor='demo', actor_role='operator')['map_version']
        reg.verify_map_version(mv['map_version_id'], status='VERIFIED', evidence={'method': 'demo-only synthetic'}, actor='demo', actor_role='admin', reason='demo')
        self.mv = mv
        context, dispatch = fleet.safety_context, fleet.dispatch_next
        fleet.safety_context = lambda r, *a, **k: {'ok': True} if r == rid else context(r, *a, **k)
        fleet.dispatch_next = lambda r: None if r == rid else dispatch(r)
        fleet.hello(rid, {'boot_id': 'mock-' + fleet.boot_id[:6], 'protocol_version': 2, 'safety_contract_version': 1, 'mode': 'mock', 'simulated': True, 'host': 'MOCK'})
        self.epoch = fleet.lease_action(rid, OPERATOR, 'acquire', 300)['epoch']
        fleet._mode_save(rid, dict(fleet._mode_new('NAVIGATION', None, 't'), transition=None, epoch=self.epoch, owner='operator', agent_boot=fleet.robots[rid]['agent']['boot_id']))
        sha = mv['sha256']['pgm_sha256'] if 'sha256' in mv else mv['pgm_sha256']
        fleet._nav_save(rid, {'request_id': 'nqdemo', 'map_version_id': mv['map_version_id'], 'pgm_sha256': sha, 'initial_pose': {'x': 0, 'y': 0, 'yaw': 0, 'seq': 1}})
        self.tick()
        for name, x in (('MC관 1층 안내 데스크(MOCK)', 0.0), ('MC관 1층 회의실(MOCK)', 0.5)):
            fleet.upsert_destination(OPERATOR, {'name': name, 'map_version_id': mv['map_version_id'], 'x': x, 'y': 0.0, 'area_id': self.area})
        fleet.set_guide_service(OPERATOR, {'robot_id': rid, 'enabled': True})
        self.started = {}

    def tick(self):
        f, rid = self.fleet, 'mockguide'
        with f.lock:
            if f.lease_view(rid):
                f.lease_action(rid, OPERATOR, 'renew', 300)
            r = f.robots[rid]
            r.update(online=True, reconciled=True, state_ts=time.time(), last_seen=time.time(), state={
                'execution': {'active': None, 'nav2_goals': {'active_count': 0}}, 'safety_gate': {'status': 'NO_DATA'},
                'localization': {'status': 'CONFIRMED', 'request_id': 'nqdemo', 'map_version_id': self.mv['map_version_id'], 'initial_pose_seq': 1}})
            for m in f.db.q("SELECT mission_id,status,cancel_requested FROM missions WHERE robot_id=? AND status IN ('QUEUED','EXECUTING','CANCELING')", (rid,)):
                born = self.started.setdefault(m['mission_id'], time.time())
                age = time.time() - born
                new = 'CANCELED' if m['cancel_requested'] else 'SUCCEEDED' if age > 40 else 'EXECUTING' if age > 8 else None
                if new and new != m['status']:
                    f.db.x('UPDATE missions SET status=? WHERE mission_id=?', (new, m['mission_id']))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run')
    ap.add_argument('--port', type=int, default=18650)
    ap.add_argument('--gateway-port', type=int, default=18651)
    ap.add_argument('--visitor-base-url', default=None)
    ap.add_argument('--browser-test', action='store_true')
    a = ap.parse_args()
    os.umask(0o077)
    run = ROOT / 'local_data/d29_integ2_1204' / a.run
    run.mkdir(parents=True)                                  # 기존 실행 폴더는 덮어쓰지 않는다
    prepare(run / 'data')
    init_tokens(str(run / 'runtime'), str(run / 'runtime' / 'secrets'), ['limo', 'mockguide'])
    db = DB(str(run / 'runtime' / 'fleet.db'))
    reg = MapRegistry(str(run / 'data' / 'map_registry.db'), str(run / 'data' / 'map_store'))
    fleet = Fleet(db, Cfg(onboard_locked_mapping=True, onboard_allow_motion=True))
    fleet.map_registry = reg
    fleet.visitor_base_url = a.visitor_base_url
    auth = (TestAuth if a.browser_test else Auth)(str(run / 'runtime'))
    servers = Servers(fleet, auth, ['127.0.0.1'], a.port, map_registry=reg)
    gateway = visitor_gateway.serve(a.gateway_port, a.port)
    threading.Thread(target=gateway.serve_forever, daemon=True).start()
    replay = Replay(fleet)
    mock = MockGuide(fleet, reg)
    scenario_file = run / 'scenario'
    scenario_file.write_text('mapping')
    link = fleet.create_visitor_link(ADMIN, {'label': 'demo', 'ttl_s': 3600})
    base = a.visitor_base_url or f'http://127.0.0.1:{a.gateway_port}'
    landing = run / 'open-visitor.html'                      # 토큰이 든 파일: 600 권한, Git 제외 폴더
    landing.write_text(f'<!doctype html><meta charset="utf-8"><a href="{base}{link["path"]}">방문자 안내 열기</a>\n')

    def feed():
        while not servers.stop_evt.is_set():
            try:
                mock.tick()
                replay.tick(scenario_file.read_text().strip(), mock.mv)
            except Exception as error:                       # 시연 재생 오류는 숨기지 않고 로그에 남긴다
                print('feed error:', type(error).__name__, error, flush=True)
            servers.stop_evt.wait(0.7)

    threading.Thread(target=feed, daemon=True).start()
    stop = lambda *_: servers.stop_evt.set()
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    print(f'operator  http://127.0.0.1:{a.port}/\nvisitor gateway http://127.0.0.1:{a.gateway_port}/\nrun folder {run}', flush=True)
    try:
        servers.serve_forever()
    finally:
        # 종료 절차: 링크 폐기, 안내 서비스 중지, 미처리 요청·임무를 남기지 않는다
        for item in fleet.visitor_links():
            if item['active']:
                fleet.revoke_visitor_link(ADMIN, item['link_id'])
        fleet._expire_waiting('SERVICE_CLOSED')
        db.x("UPDATE missions SET status='CANCELED' WHERE status IN ('QUEUED','DISPATCHED','ACCEPTED','EXECUTING','CANCELING')")
        left = db.one("SELECT (SELECT COUNT(*) FROM guide_requests WHERE status IN ('RECEIVED','QUEUED'))+"
                      "(SELECT COUNT(*) FROM missions WHERE status IN ('QUEUED','DISPATCHED','ACCEPTED','EXECUTING','CANCELING')) n")['n']
        gateway.shutdown()
        gateway.server_close()
        reg.close()
        print(f'stopped; active links revoked, unfinished requests/missions left: {left}', flush=True)


if __name__ == '__main__':
    main()
