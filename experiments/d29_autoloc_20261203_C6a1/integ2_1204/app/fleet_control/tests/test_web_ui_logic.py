"""[2026-12-04] 지도 상태 표시(map_status.js)와 방문자 링크 주소 검사(guide_panel.js)의 순수 계산부 시험(node)."""
import json
import subprocess
import unittest
from pathlib import Path

STATIC = Path(__file__).resolve().parents[1] / 'server' / 'fleet_server' / 'static'


def node(expr):
    script = (f"const M=require({json.dumps(str(STATIC / 'map_status.js'))});"
              f"console.log(JSON.stringify({expr}))")
    return json.loads(subprocess.run(['node', '-e', script], capture_output=True, text=True, check=True).stdout)


def robot(**state):
    return {'online': True, 'state_age_s': 0.5, 'map_meta': {'width': 1}, 'state': state}


def describe(**kw):
    return node(f'M.describe({json.dumps(kw)})')


class MapStatus(unittest.TestCase):
    def test_live_mapping_is_not_a_version_error(self):
        none = robot(map_version_id=None, localization_map_version_id=None, map_verified=False)
        for st in ('STARTING', 'MAPPING', 'PAUSED', 'SAVING'):
            d = describe(robot=none, mappingState=st)
            self.assertEqual((d['key'], d['tone']), ('mapping', 'info'), st)
            flags = node(f'M.flags({json.dumps(dict(robot=none, mappingState=st))})')
            self.assertEqual(flags, ['맵핑 중(저장 전)'])
        self.assertIn('저장 전', node('M.noneNote("MAPPING", null)'))

    def test_failures_stay_visible(self):
        none = robot()
        self.assertEqual(describe(disconnected=True, robot=none, mappingState='MAPPING')['key'], 'comm')
        self.assertEqual(describe(robot=dict(none, online=False), mappingState='MAPPING')['key'], 'offline')
        self.assertEqual(describe(robot=dict(none, state_age_s=3.0), mappingState='MAPPING')['key'], 'stale')
        self.assertEqual(describe(robot=dict(none, state_age_s=None))['key'], 'stale')
        self.assertEqual(describe(robot=none, mappingState='UNKNOWN')['tone'], 'bad')
        self.assertEqual(describe(robot=none, mappingState='FAILED')['tone'], 'bad')

    def test_saved_map_navigation_conditions(self):
        ok = robot(map_version_id='m1', localization_map_version_id='m1', map_verified=True, localization_status='CONFIRMED')
        self.assertEqual(describe(robot=ok)['key'], 'nav')
        for change, key in (({'map_verified': False}, 'nav_unready'), ({'localization_status': 'CONVERGING'}, 'nav_unready'),
                            ({'localization_map_version_id': 'm2'}, 'nav_mismatch'), ({'localization_map_version_id': None}, 'nav_unready')):
            bad = robot(**dict(ok['state'], **change))
            d = describe(robot=bad)
            self.assertEqual(d['key'], key, change)
            self.assertNotEqual(d['tone'], 'ok')

    def test_saved_map_view_and_live_map(self):
        self.assertEqual(describe(robot=robot(), preview={'verification_status': 'UNVERIFIED'})['key'], 'saved')
        self.assertEqual(describe(robot=robot())['key'], 'live')
        self.assertEqual(describe(robot=dict(robot(), map_meta=None))['key'], 'no_map')
        self.assertEqual(describe()['key'], 'none')

    def test_status_never_reports_drive_permission(self):
        ok = robot(map_version_id='m1', localization_map_version_id='m1', map_verified=True, localization_status='CONFIRMED', safety_gate='NO_DATA')
        self.assertIn('주행 승인 아님', describe(robot=ok)['summary'])


class VisitorOrigin(unittest.TestCase):
    def test_loopback_never_used_for_qr(self):
        values = ['http://localhost:8080', 'https://LOCALHOST', 'http://127.0.0.1:1', 'http://127.9.9.9', 'http://[::1]:80',
                  'http://0.0.0.0', 'http://x.localhost', 'ftp://host', 'https://u:p@host.example', 'https://host.example/path', '', 'host.example',
                  'http://2130706433', 'http://0x7f.0.0.1']
        script = (f"global.window={{}};const m=require({json.dumps(str(STATIC / 'guide_panel.js'))});"
                  "const f=m.visitorOrigin||global.window.visitorOrigin||(global.window.GuidePanel||{}).visitorOrigin;"
                  f"console.log(JSON.stringify({json.dumps(values)}.concat(['https://TAILNET_HOST','http://192.0.2.5:8443/']).map(f)))")
        out = json.loads(subprocess.run(['node', '-e', script], capture_output=True, text=True, check=True).stdout)
        self.assertEqual([v for v, x in zip(values, out) if 'origin' in x or 'error' not in x], [], out)
        self.assertEqual([x.get('origin') for x in out[len(values):]], ['https://TAILNET_HOST', 'http://192.0.2.5:8443'], out)


if __name__ == '__main__':
    unittest.main(verbosity=2)
