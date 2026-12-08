#!/usr/bin/env python3
"""D6 통합 배포 파이프라인 연결 및 실패 차단 검증 시험."""
from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EXP_ROOT = ROOT.parents[0]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(EXP_ROOT / 'd6_deploy_env_20261129_G4h1' / 'scripts'))
sys.path.insert(0, str(EXP_ROOT / 'd6_deploy_hardening_20261129_G4h1' / 'scripts'))

import d6_hardened_ops as ops  # noqa: E402
import d6_integrated_deploy as integ  # noqa: E402
import d6_release_packager as rp  # noqa: E402


class TestD6IntegratedPipeline(unittest.TestCase):
    def _make_bundle(self, tmp: Path, release_id: str = 'v1-rc1', git_commit: str = 'c804241a'):
        cand = tmp / 'cand'
        (cand / 'limo_dist_edge').mkdir(parents=True)
        (cand / 'limo_dist_edge' / 'gate.py').write_text('print("ok")\n')
        rel_out = tmp / 'rel_out'
        rc = rp.main([
            '--candidate-dir', str(cand),
            '--release-id', release_id,
            '--git-commit', git_commit,
            '--out-dir', str(rel_out),
            '--execute', '--confirm', 'PACKAGE_V1',
        ])
        self.assertEqual(rc, 0)
        bundle = rel_out / 'bundle'
        m_sha = ops.sha256_file(bundle / 'release_manifest.json')
        spec = {
            'release_id': release_id,
            'git_commit': git_commit,
            'approved_manifest_sha256': m_sha,
        }
        return bundle, spec

    def test_integrated_happy_path_and_dry_run_default(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            bundle, spec = self._make_bundle(t)
            ws_old = t / 'ws_old'
            ws_new = t / 'ws_new'
            ws_old.mkdir()
            ws_new.mkdir()
            cur = t / 'd6_current'
            cur.symlink_to(ws_old)
            bsrc = t / 'old_env'
            bsrc.mkdir()
            (bsrc / 'cfg.yaml').write_text('a: 1\n')
            bout = t / 'backup'
            sample_status = {k: 'ok' for k in ops.REQUIRED_GATE_STATUS_KEYS}

            # Dry-run does not switch
            res_dry = integ.run_integrated_deploy(
                bundle, spec, 'aarch64', cur, ws_new, bsrc, bout, None,
                sample_status, ['require_operator_unlatch'],
                env_map={'AMENT_PREFIX_PATH': '/opt/ros/humble'}, execute=False,
            )
            self.assertTrue(res_dry['ok'])
            self.assertFalse(res_dry['switched'])
            self.assertEqual(cur.resolve(), ws_old.resolve())

            # Execute switches cleanly
            res_exec = integ.run_integrated_deploy(
                bundle, spec, 'aarch64', cur, ws_new, bsrc, bout, None,
                sample_status, ['require_operator_unlatch'],
                env_map={'AMENT_PREFIX_PATH': '/opt/ros/humble'}, execute=True, confirm='INTEGRATED_DEPLOY',
            )
            self.assertTrue(res_exec['ok'])
            self.assertTrue(res_exec['switched'])
            self.assertEqual(cur.resolve(), ws_new.resolve())

    def test_valid_sha256_but_unapproved_manifest_blocks_switch(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            bundle, _ = self._make_bundle(t, release_id='rogue-v1', git_commit='deadbeef')
            approved = {'release_id': 'v1-rc1', 'git_commit': 'c804241a', 'approved_manifest_sha256': '0' * 64}
            ws_old = t / 'ws_old'
            ws_new = t / 'ws_new'
            ws_old.mkdir()
            ws_new.mkdir()
            cur = t / 'd6_current'
            cur.symlink_to(ws_old)
            sample_status = {k: 'ok' for k in ops.REQUIRED_GATE_STATUS_KEYS}

            res = integ.run_integrated_deploy(
                bundle, approved, 'aarch64', cur, ws_new, None, None, None,
                sample_status, ['require_operator_unlatch'],
                env_map={'AMENT_PREFIX_PATH': '/opt/ros/humble'}, execute=True, confirm='INTEGRATED_DEPLOY',
            )
            self.assertFalse(res['ok'])
            self.assertEqual(res['blocked_at'], 'approved_manifest')
            self.assertFalse(res['switched'])
            self.assertEqual(cur.resolve(), ws_old.resolve())

    def test_failures_block_switch_dirty_env_secret_leak_build_fail(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            bundle, spec = self._make_bundle(t)
            ws_old = t / 'ws_old'
            ws_new = t / 'ws_new'
            ws_old.mkdir()
            ws_new.mkdir()
            cur = t / 'd6_current'
            cur.symlink_to(ws_old)
            sample_status = {k: 'ok' for k in ops.REQUIRED_GATE_STATUS_KEYS}

            # 1. Dirty ROS2 overlay blocks switch
            r1 = integ.run_integrated_deploy(
                bundle, spec, 'aarch64', cur, ws_new, None, None, None,
                sample_status, ['require_operator_unlatch'],
                env_map={'AMENT_PREFIX_PATH': '/home/ROBOT_USER/Capstone1_limo/robot_ws/install:/opt/ros/humble'},
                execute=True, confirm='INTEGRATED_DEPLOY',
            )
            self.assertFalse(r1['ok'])
            self.assertEqual(r1['blocked_at'], 'clean_ros_env')
            self.assertEqual(cur.resolve(), ws_old.resolve())

            # 2. Secret in log blocks switch
            logs = t / 'logs'
            logs.mkdir()
            (logs / 'deploy.log').write_text('-----BEGIN PRIVATE KEY-----\n')
            r2 = integ.run_integrated_deploy(
                bundle, spec, 'aarch64', cur, ws_new, None, None, logs,
                sample_status, ['require_operator_unlatch'],
                env_map={'AMENT_PREFIX_PATH': '/opt/ros/humble'}, execute=True, confirm='INTEGRATED_DEPLOY',
            )
            self.assertFalse(r2['ok'])
            self.assertEqual(r2['blocked_at'], 'secret_scan')
            self.assertEqual(cur.resolve(), ws_old.resolve())

            # 3. Build failure blocks switch
            r3 = integ.run_integrated_deploy(
                bundle, spec, 'aarch64', cur, ws_new, None, None, None,
                sample_status, ['require_operator_unlatch'], build_ok=False,
                env_map={'AMENT_PREFIX_PATH': '/opt/ros/humble'}, execute=True, confirm='INTEGRATED_DEPLOY',
            )
            self.assertFalse(r3['ok'])
            self.assertEqual(r3['blocked_at'], 'build_or_switch')
            self.assertEqual(cur.resolve(), ws_old.resolve())


if __name__ == '__main__':
    unittest.main(verbosity=2)
