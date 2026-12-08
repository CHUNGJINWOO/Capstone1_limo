"""Unit tests of the read-only real runner with a fake Mission Manager client (no network, no RMF, no robot).
Run: PYTHONPATH=<fleet_rmf>/fleet_control/rmf_adapter:<this folder> python3 -I tests/test_readonly_runner.py"""
import copy, json, os, sys, tempfile, time, unittest
from limo_rmf_adapter.mission_client import MissionApiUnavailable, MissionApiError
from limo_rmf_adapter.runner import LINK_OK, LINK_OFFLINE, LINK_ROBOT_OFFLINE, LINK_RECONCILE
from limo_rmf_real.readonly_runner import ReadOnlyRunner, meta_matches, READ_ONLY_REASON
from limo_rmf_real.frame_guard import FrameGuard, evaluate_confirmation, write_confirmation
import numpy as np
from limo_rmf_real import map_identity as mi

CANON = np.full((224, 313), 255, dtype=np.uint8); CANON[0, :] = 0; CANON[:, 0] = 0
H = mi.content_sha256(CANON)
EXP = {'resolution': 0.05, 'origin': [-2.27, -7.6], 'width': 313, 'height': 224, 'origin_tol_m': 0.026,
       'content_sha256': H, 'map_id': 'map_002@run_010#' + H[:12], 'shape': [224, 313]}
BOOT = 'boot-A'
GOOD = {'resolution': 0.05, 'width': 313, 'height': 224, 'origin_x': -2.27, 'origin_y': -7.6, 'origin_yaw': 0.0, 'frame_id': 'map'}
ROBOT = {'agent': {'boot_id': BOOT}, 'online': True, 'reconciled': True, 'reconciliation_required': False,
         'state': {'pose': {'status': 'OK', 'frame_id': 'map', 'x': 1.0, 'y': -0.5, 'yaw_rad': 0.1}, 'battery': {'percent': 50}}}


class Fake:
    def __init__(self): self.calls = []; self.meta = dict(GOOD); self.robot = copy.deepcopy(ROBOT); self.down = False; self.no_map = False; self.canon = CANON.copy()
    def _guard(self):
        if self.down: raise MissionApiUnavailable('ConnectionError')
    def get_robot(self, rid): self.calls.append(('GET', 'robot')); self._guard(); return copy.deepcopy(self.robot)
    def _req(self, method, path, body=None):
        self.calls.append((method, path)); self._guard()
        if self.no_map: raise MissionApiError(404, 'no_map', 'none')
        return 200, {'version': 1, 'meta': dict(self.meta)}
    def lease(self, *a, **k): self.calls.append(('LEASE',)); raise AssertionError('lease must never be requested')
    def create_mission(self, *a, **k): self.calls.append(('CREATE',)); raise AssertionError('mission must never be created')
    def cancel_mission(self, *a, **k): self.calls.append(('CANCEL',)); raise AssertionError('cancel must never be called')
    def get_me(self): return {'name': 'viewer', 'role': 'viewer'}


class TGuard(FrameGuard):
    def __init__(self, fake, *a, **k): super().__init__(*a, **k); self.fake = fake
    def _fetch_png(self, client, robot_id): return mi.canonical_to_png_bytes(self.fake.canon), '1'


def make(fake, confirm=True, boot=BOOT):
    d = tempfile.mkdtemp(); logs = []
    cp = os.path.join(d, 'conf.json')
    if confirm: write_confirmation(cp, EXP, boot, {'x': 1.0, 'y': -0.5, 'yaw_rad': 0.1}, 'unit test')
    g = TGuard(fake, EXP, cp, png_poll_s=0.0, log=logs.append)
    r = ReadOnlyRunner(fake, 'ROBOT_USER', os.path.join(d, 'st.json'), log=logs.append, expected_map=EXP, poll_s=0.05, map_poll_s=0.0, guard=g)
    r.conf_path = cp
    return r, logs


def tick(r, n=3):
    for _ in range(n): r._tick()


class T(unittest.TestCase):
    def test_meta_matches(self):
        self.assertTrue(meta_matches(GOOD, EXP)[0])
        self.assertTrue(meta_matches(dict(GOOD, origin_x=-2.27 + 0.02), EXP)[0])           # within half a cell
        for bad in (dict(GOOD, origin_x=-2.0), dict(GOOD, width=200), dict(GOOD, resolution=0.025), dict(GOOD, origin_yaw=0.3), dict(GOOD, frame_id='odom')):
            self.assertFalse(meta_matches(bad, EXP)[0], bad)
        self.assertFalse(meta_matches(None, EXP)[0])

    def test_frame_ok_passes_pose_and_link_ok(self):
        f = Fake(); r, _ = make(f); tick(r)
        s = r.snapshot(); self.assertEqual(s['link'], LINK_OK); self.assertEqual(s['robot']['state']['pose']['status'], 'OK')

    def test_frame_mismatch_hides_pose(self):
        f = Fake(); f.meta = dict(GOOD, width=120, height=90, origin_x=-1.0, origin_y=-1.0)   # a growing live SLAM map of another session
        r, logs = make(f); tick(r)
        s = r.snapshot(); self.assertEqual(s['link'], LINK_RECONCILE); self.assertEqual(s['robot']['state']['pose']['status'], 'FRAME_MISMATCH')
        self.assertFalse(s['frame_ok']); self.assertTrue(any('frame guard BLOCKING' in e['msg'] if isinstance(e, dict) else 'frame guard BLOCKING' in str(e) for e in r.events))

    def test_no_map_blocks(self):
        f = Fake(); f.no_map = True; r, _ = make(f); tick(r)
        self.assertEqual(r.snapshot()['robot']['state']['pose']['status'], 'FRAME_MISMATCH')

    def test_new_session_after_registration_blocks_again(self):
        f = Fake(); r, _ = make(f); tick(r); self.assertEqual(r.snapshot()['link'], LINK_OK)
        f.meta = dict(GOOD, width=140); tick(r); s = r.snapshot()
        self.assertEqual(s['link'], LINK_RECONCILE); self.assertEqual(s['robot']['state']['pose']['status'], 'FRAME_MISMATCH')
        f.meta = dict(GOOD); tick(r); self.assertEqual(r.snapshot()['link'], LINK_OK)

    def test_offline_and_resync(self):
        f = Fake(); r, _ = make(f); tick(r); f.down = True; tick(r, 3)
        self.assertEqual(r.snapshot()['link'], LINK_OFFLINE)
        f.down = False; tick(r); self.assertEqual(r.snapshot()['link'], LINK_OK)
        f.robot['online'] = False; tick(r); self.assertEqual(r.snapshot()['link'], LINK_ROBOT_OFFLINE)

    def test_no_task_motion_or_lease_ever(self):
        f = Fake(); r, _ = make(f); tick(r)
        done = []
        class Cb:
            def done(self, gen, ok, reason): done.append((ok, reason))
            def progress(self, *a): done.append('progress')
        r.follow_path([(1.0, 1.0, 0.0), (2.0, 1.0, 0.0)], Cb()); r.stop()
        self.assertEqual(done, [(False, READ_ONLY_REASON)])
        self.assertEqual(r.check_available_now(), (False, READ_ONLY_REASON))
        r.start(); time.sleep(0.3); r.close()
        self.assertTrue(all(c[0] == 'GET' for c in f.calls), f.calls[:5])     # only GET requests; LEASE/CREATE/CANCEL would have asserted

    def test_same_meta_different_content_blocks(self):
        f = Fake(); f.canon[100, 100] = 0                      # one wall cell added, meta identical
        r, _ = make(f); tick(r); s = r.snapshot()
        self.assertEqual(s['link'], LINK_RECONCILE); self.assertFalse(s['frame_ok']); self.assertIn('CONTENT differs', s['frame_reason'])
        self.assertEqual(s['robot']['state']['pose']['status'], 'FRAME_MISMATCH')

    def test_no_confirmation_blocks(self):
        f = Fake(); r, _ = make(f, confirm=False); tick(r); s = r.snapshot()
        self.assertFalse(s['frame_ok']); self.assertIn('no localization confirmation', s['frame_reason'])

    def test_confirmation_of_other_boot_blocks(self):
        f = Fake(); r, _ = make(f, boot='boot-OLD'); tick(r); self.assertIn('previous Agent boot', r.snapshot()['frame_reason'])

    def test_pose_jump_latches_until_new_confirmation(self):
        f = Fake(); r, _ = make(f); tick(r); self.assertEqual(r.snapshot()['link'], LINK_OK)
        f.robot['state']['pose'].update(x=3.5, y=1.5); tick(r)          # teleport (AMCL re-localised / new frame)
        s = r.snapshot(); self.assertEqual(s['link'], LINK_RECONCILE); self.assertIn('jump', s['frame_reason'])
        tick(r); self.assertFalse(r.snapshot()['frame_ok'])              # stays latched without new confirmation
        time.sleep(0.05); write_confirmation(r.conf_path, EXP, BOOT, {'x': 3.5, 'y': 1.5, 'yaw_rad': 0.0}, 'again'); tick(r)
        self.assertEqual(r.snapshot()['link'], LINK_OK)

    def test_confirmation_rules(self):
        now = time.time(); c = write_confirmation(os.path.join(tempfile.mkdtemp(), 'c.json'), EXP, BOOT, {}, 'x', now=now)
        self.assertTrue(evaluate_confirmation(c, EXP, BOOT, now + 10)[0])
        self.assertFalse(evaluate_confirmation(c, EXP, BOOT, now + 5 * 3600)[0])                 # too old
        self.assertFalse(evaluate_confirmation(dict(c, content_sha256='0' * 64), EXP, BOOT, now)[0])
        self.assertFalse(evaluate_confirmation(dict(c, map_id='map_001@x'), EXP, BOOT, now)[0])
        self.assertFalse(evaluate_confirmation(c, EXP, None, now)[0])
        self.assertFalse(evaluate_confirmation(c, EXP, BOOT, now, trip_t=now + 1)[0])
        self.assertFalse(evaluate_confirmation(dict(c, confirmed_at=now + 999), EXP, BOOT, now)[0])
        self.assertFalse(evaluate_confirmation(None, EXP, BOOT, now)[0])

    def test_guard_requires_content_identity(self):
        with self.assertRaises(ValueError): FrameGuard({k: v for k, v in EXP.items() if k != 'content_sha256'}, '/nonexistent')

    def test_requires_expected_map(self):
        with self.assertRaises(ValueError): ReadOnlyRunner(Fake(), 'ROBOT_USER', os.path.join(tempfile.mkdtemp(), 's.json'), expected_map=None)


if __name__ == '__main__':
    unittest.main(verbosity=2)
