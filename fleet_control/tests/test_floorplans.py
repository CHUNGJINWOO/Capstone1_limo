"""Synthetic display registration, transform and role checks over loopback HTTP."""

import hashlib
import json
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.parse import quote
from urllib.request import Request, urlopen

SERVER = Path(__file__).resolve().parents[1] / 'server'
sys.path.insert(0, str(SERVER))
sys.path.insert(0, str(SERVER.parent / 'tools'))

from fleet_server.auth import Auth, Principal, init_tokens
from fleet_server.db import DB
from fleet_server.floorplans import fit_alignment
from fleet_server.http_api import Servers
from fleet_server.map_registry import MapRegistry, canonical_to_png_bytes
from fleet_server.service import Fleet
from register_floorplans import install


class FloorplanTests(unittest.TestCase):
    def test_alignment_rotation_reflection_and_holdout(self):
        # map metres -> display pixels: u=10+2y, v=20+2x.
        pts = [([0, 0], [10, 20]), ([1, 1], [12, 22]),
               ([2, 0], [10, 24]), ([1, 2], [14, 22])]
        record = {'points': [{'map': p, 'pixel': q} for p, q in pts], 'max_error_m': .1}
        fit = fit_alignment(record, (60, 60))
        for actual, expected in zip(fit['matrix'], [0, 2, 10, 2, 0, 20], strict=True):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(fit['check_error_m'], 0)
        record['points'][-1]['pixel'] = [25, 22]
        with self.assertRaisesRegex(ValueError, 'tolerance'):
            fit_alignment(record, (60, 60))
        record['points'][1]['map'] = [1, 0]
        with self.assertRaisesRegex(ValueError, 'collinear'):
            fit_alignment(record, (60, 60))

    def test_registration_and_http(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            reg = MapRegistry(str(root / 'map_registry.db'), str(root / 'map_store'))
            self.addCleanup(reg.close)
            reg.create_facility('synthetic', 'Synthetic')
            reg.create_building('demo', 'synthetic', 'Demo')
            reg.create_floor('sample-slam', 'demo', 'F2')
            pgm = b'P5\n2 2\n255\n' + bytes([0, 254, 205, 254])
            yaml = b'image: map.pgm\nresolution: 0.05\norigin: [-1, 2, 0.25]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
            mv = reg.register_map_bundle(floor_id='sample-slam', label='sample', yaml_bytes=yaml, pgm_bytes=pgm)['map_version']
            mid = mv['map_version_id']
            src = root / 'input'
            src.mkdir()
            png = canonical_to_png_bytes(2, 2, bytes([0, 254, 205, 254]))
            (src / 'sample-f1.png').write_bytes(png)
            scene = dict(label='Sample exhibit', basis='synthetic', height_m=2.4,
                         floor=[0, 0, 4, 6], walls=[[0, 0, 4, 0]])
            raw_scene = json.dumps(scene).encode()
            (src / 'sample-f1.3d.json').write_bytes(raw_scene)
            manifest = {'schema_version': 1, 'floors': {
                'sample-f1': {'new_floor': {'building_id': 'demo', 'level_name': 'F1'},
                              'image_sha256': hashlib.sha256(png).hexdigest(), 'visitor_visible': True,
                              'model3d': {'sha256': hashlib.sha256(raw_scene).hexdigest()}},
                'sample-slam': {'slam_display_version': mid, 'slam_versions': [mid]},
            }}
            file = src / 'catalog.json'
            file.write_text(json.dumps(manifest))
            install(root, file)
            install(root, file)
            self.assertEqual(reg.get_map_version(mid)['verification_status'], 'UNVERIFIED')
            self.assertEqual(reg.read_bundle_file(mid, 'map.pgm'), pgm)
            init_tokens(str(root), str(root / 'sec'), ['robot'])
            db = DB(str(root / 'fleet.db'))
            self.addCleanup(db.c.close)
            fleet = Fleet(db, SimpleNamespace(offline_after_s=5, command_ttl_s=60, resend_after_s=.1))
            token = fleet.create_visitor_link(Principal('test', 'admin'), {})['token']
            srv = Servers(fleet, Auth(str(root)), ['127.0.0.1'], 0, map_registry=reg)
            t = threading.Thread(target=srv.serve_forever, daemon=True)
            t.start()
            self.addCleanup(t.join, 3)
            self.addCleanup(srv.stop_evt.set)
            base = f'http://127.0.0.1:{srv.srvs[0].server_address[1]}/api/v1'

            def get(path, role=None, method='GET', payload=None):
                hdr = {}
                if role == 'visitor':
                    hdr = {'Authorization': 'Visitor ' + token, 'X-Visitor-Session': 'synthetic1234567890'}
                elif role:
                    secret = (root / 'sec' / f'{role}.token').read_text().strip()
                    hdr = {'Authorization': 'Bearer ' + secret}
                try:
                    with urlopen(Request(base + path, headers=hdr, method=method, data=payload), timeout=4) as r:
                        return r.status, r.read()
                except HTTPError as e:
                    with e:
                        return e.code, e.read()

            op = '/map-registry/floorplans/'
            vis = '/visitor/floorplans/'
            self.assertEqual(get(op+'sample-f1/display', 'viewer'), (200, png))
            self.assertEqual(get(op+'sample-f1/display')[0], 401)
            self.assertEqual(get(op+'sample-f1/display', 'agent-robot')[0], 403)
            self.assertEqual(get(vis+'sample-f1/display', 'visitor'), (200, png))
            self.assertEqual(get(vis+'sample-slam/display', 'visitor')[0], 404)
            self.assertEqual(get(vis+'sample-f1/display', 'visitor', 'POST')[0], 404)
            self.assertEqual(get(op+'sample-slam/slam/'+quote(mid, safe=''), 'viewer')[0], 200)
            self.assertEqual(get(op+'sample-f1/slam/'+quote(mid, safe=''), 'viewer')[0], 404)
            registered = json.loads(get('/visitor/catalog', 'visitor')[1])
            self.assertEqual([f['floor_id'] for f in registered['floors']], ['sample-f1'])
            self.assertEqual(json.loads(get('/visitor/destinations?floor_id=sample-f1', 'visitor')[1]),
                             {'destinations': []})
            self.assertEqual(get('/visitor/requests', 'visitor', 'POST', b'{"destination_id":"not-registered"}')[0], 404)
            self.assertEqual(json.loads(get(op+'sample-f1', 'viewer')[1])['model3d']['basis'], 'synthetic')
            self.assertEqual(get(op+'sample-f1/model3d', 'viewer'), (200, raw_scene))
            self.assertEqual(get(op+'sample-f1/model3d', 'agent-robot')[0], 403)
            self.assertEqual(get(vis+'sample-f1/model3d', 'visitor')[0], 404)
            manifest['floors']['sample-f1']['model3d']['visitor_visible'] = True
            file.write_text(json.dumps(manifest))
            install(root, file)
            self.assertEqual(get(vis+'sample-f1/model3d', 'visitor'), (200, raw_scene))
            (root / 'floorplans' / 'sample-f1.3d.json').write_bytes(b'corrupt')
            self.assertEqual(get(op+'sample-f1/model3d', 'viewer')[0], 404)
            self.assertIsNone(json.loads(get(op+'sample-f1', 'viewer')[1])['model3d'])
            campus = root / 'floorplans' / 'campus.json'
            campus_png = campus.with_suffix('.png')
            campus_png.write_bytes(png)
            campus_item = dict(code='A', name='Demo', point=[.5, .6], image_point=[.4, .3],
                               building_id='demo', entry_floor_id='sample-f1')
            campus_data = {'schema_version': 1, 'buildings': [campus_item],
                           'illustration': {'sha256': hashlib.sha256(png).hexdigest()}}
            campus.write_text(json.dumps(campus_data))
            op_campus, vis_campus = '/map-registry/campus', '/visitor/campus'
            self.assertEqual(get(op_campus, 'agent-robot')[0], 403)
            self.assertEqual(get(op_campus, None)[0], 401)
            self.assertEqual(get(op_campus+'/image.png', 'viewer'), (200, png))
            self.assertEqual(json.loads(get(op_campus, 'viewer')[1])['buildings'][0], campus_item)
            visitor_data = json.loads(get(vis_campus, 'visitor')[1])
            self.assertNotIn('image_point', visitor_data['buildings'][0])
            self.assertEqual(get(vis_campus+'/image.png', 'visitor')[0], 404)
            campus_data['illustration']['visitor_visible'] = True
            campus.write_text(json.dumps(campus_data))
            self.assertEqual(get(vis_campus+'/image.png', 'visitor'), (200, png))
            self.assertEqual(get(vis_campus, 'visitor', 'POST', b'{}')[0], 404)
            campus_png.write_bytes(b'corrupt')
            self.assertEqual(get(op_campus+'/image.png', 'viewer')[0], 404)
            (root / 'floorplans' / 'sample-f1.png').write_bytes(b'corrupt')
            self.assertEqual(get(op+'sample-f1/display', 'viewer')[0], 404)


if __name__ == '__main__':
    unittest.main()
