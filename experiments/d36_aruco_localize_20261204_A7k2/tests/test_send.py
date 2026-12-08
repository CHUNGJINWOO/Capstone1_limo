#!/usr/bin/env python3
"""격리 시험: d31 관제 서버(루프백, 임시 폴더)에 marker_ctl send 를 실제 HTTP 로 보낸다. 로봇 Agent 는 상태만 흉내 내는 MOCK."""
import argparse
import contextlib
import io
import json
import socket
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
APP = ROOT.parent / 'd31_final_integration_20261204_F1n0/app/fleet_control'
sys.path.insert(0, str(ROOT / 'aruco'))
sys.path.insert(0, str(APP / 'server'))
import marker_ctl as ctl                                     # noqa: E402
from fleet_server.__main__ import Cfg                        # noqa: E402
from fleet_server.auth import Auth, Principal, init_tokens   # noqa: E402
from fleet_server.db import DB                               # noqa: E402
from fleet_server.http_api import Servers                    # noqa: E402
from fleet_server.map_registry import MapRegistry            # noqa: E402
from fleet_server.service import Fleet                       # noqa: E402

OP = Principal('operator', 'operator')


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def pgm(w=80, h=80):
    px = bytearray([254]) * (w * h)
    for i in range(w):
        px[i] = px[(h - 1) * w + i] = 0
    return f'P5\n{w} {h}\n255\n'.encode() + bytes(px)


class Send(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        t = Path(cls.tmp.name)
        cls.data = t / 'runtime'
        init_tokens(str(cls.data), str(cls.data / 'secrets'), ['limo'])
        reg = MapRegistry(str(t / 'maps.db'), str(t / 'store'))
        reg.create_facility('t', 'test', actor='t')
        reg.create_building('mc', 't', 'MC', actor='t')
        reg.create_floor('mc_f3', 'mc', '3F', actor='t')
        reg.create_area('a', 'mc_f3', 'test', actor='t')
        mv = reg.register_map_bundle(floor_id='mc_f3', label='synthetic', yaml_bytes=(
            b'image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [-2.0, -2.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'),
            pgm_bytes=pgm(), actor='t', actor_role='operator')['map_version']
        reg.verify_map_version(mv['map_version_id'], status='VERIFIED', evidence={'method': 'synthetic'}, actor='t', actor_role='admin', reason='t')
        cls.mv = mv['map_version_id']
        # 12-04 dec3 NAV 서버와 같은 '온보드 NAV 프로파일'(--onboard-navigation)
        cls.fleet = fleet = Fleet(DB(str(t / 'fleet.db')), Cfg(onboard_navigation=True, onboard_allow_motion=True))
        fleet.map_registry = reg
        cls.port = free_port()
        cls.servers = Servers(fleet, Auth(str(cls.data)), ['127.0.0.1'], cls.port, map_registry=reg)
        threading.Thread(target=cls.servers.serve_forever, daemon=True).start()
        time.sleep(0.5)
        fleet.hello('limo', {'boot_id': 'mockboot', 'protocol_version': 2, 'safety_contract_version': 1, 'mode': 'real',
                             'simulated': False, 'host': 'MOCK', 'navigation_localization': True, 'navigation_profile': 'onboard_nav'})
        sha = mv['sha256']['pgm_sha256'] if 'sha256' in mv else mv['pgm_sha256']
        fleet._nav_save('limo', {'request_id': 'req1', 'map_version_id': cls.mv, 'pgm_sha256': sha, 'yaml_sha256': 'x', 'map_verified': True, 'initial_pose': None})
        cls.answer, cls.delivered, cls.stop = True, [], False
        threading.Thread(target=cls.agent, daemon=True).start()

    @classmethod
    def agent(cls):
        f, seq, applied = cls.fleet, 0, None
        while not cls.stop:
            with f.lock:
                want = f.navigation_for_agent('limo') or {}
                pose = want.get('initial_pose')
                if pose and pose['seq'] != applied:
                    applied = pose['seq']
                    cls.delivered.append(pose)
                seq += 1
                loc = {'status': 'CONFIRMED' if cls.answer and applied else 'WAIT_INITIAL_POSE', 'request_id': 'req1',
                       'map_version_id': cls.mv, 'initial_pose_seq': applied}
                f.ingest_state('limo', seq, {'localization': loc}, 'mockboot')
                f.robots['limo']['reconciled'] = True
            time.sleep(0.2)

    @classmethod
    def tearDownClass(cls):
        cls.stop = True
        cls.servers.shutdown() if hasattr(cls.servers, "shutdown") else cls.servers.stop_evt.set()
        cls.tmp.cleanup()

    def result(self, **kw):
        r = {'status': 'OK', 'map_version_id': self.mv, 'captured_epoch': time.time(), 'pose': {'x': 0.0, 'y': 0.0, 'yaw': 0.5}}
        r.update(kw)
        p = Path(self.tmp.name) / ('r%d.json' % time.time_ns())
        p.write_text(json.dumps(r))
        return argparse.Namespace(result=str(p), data=str(self.data), port=self.port)

    def refused(self, why, **kw):
        n = len(self.delivered)
        err = io.StringIO()
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(err):
            ctl.cmd_send(self.result(**kw), wait=3)
        self.assertIn(why, err.getvalue())                            # 의도한 이유로 거부됐는지까지 본다
        time.sleep(0.5)
        self.assertEqual(len(self.delivered), n)

    def test_1_refuses(self):
        self.refused('OK 가 아니라', status='AMBIGUOUS')
        self.refused('초 지났다', captured_epoch=time.time() - 600)
        self.refused('초 지났다', captured_epoch=0)
        self.refused('와 다르다', map_version_id='MC_3F#other')
        self.refused('서버가 거부했다', pose={'x': 100.0, 'y': 0.0, 'yaw': 0.0})          # 지도 밖
        self.assertIsNone(self.fleet.lease_view('limo'))               # 거부 뒤에도 제어권을 남기지 않는다

    def test_2_lease_held_by_web(self):
        other = Principal('webuser', 'operator')
        self.fleet.lease_action('limo', other, 'acquire', 60)
        try:
            self.refused('제어권을 얻지 못했다')
        finally:
            self.fleet.lease_action('limo', other, 'release')

    def test_3_delivered_and_confirmed_then_released(self):
        self.assertEqual(ctl.cmd_send(self.result(), wait=10), 0)
        self.assertAlmostEqual(self.delivered[-1]['yaw'], 0.5)
        self.assertIsNone(self.fleet.lease_view('limo'))
        self.assertEqual(self.fleet.missions('limo'), [])               # 임무·주행 요청을 만들지 않는다
        self.assertTrue(self.fleet.navigation_view('limo')['localized'])  # 제어권을 놓아도 불러온 지도·확정이 남는다

    def test_4_not_confirmed_is_failure(self):
        type(self).answer = False
        try:
            time.sleep(0.5)
            self.assertEqual(ctl.cmd_send(self.result(), wait=3), 1)
            self.assertIsNone(self.fleet.lease_view('limo'))
        finally:
            type(self).answer = True


if __name__ == '__main__':
    unittest.main(verbosity=2)
