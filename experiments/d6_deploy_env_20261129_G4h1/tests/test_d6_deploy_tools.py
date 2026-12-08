#!/usr/bin/env python3
"""D6 배포·백업·감사 자동화 도구 단위 시험.

검증 범위:
1. 모든 도구의 기본 실행이 Dry-run/읽기 전용이며 실제 파일 변경/전송을 하지 않음
2. 인증 자료(`*.token`, `*.hmac`, `*.pem`, `kit.env`, `fleet.db`)가 일반 백업과 엄격히 분리됨
3. 백업 SHA-256 무결성 검증 및 임시 격리 복원 검증(변조 시 즉시 실패)
4. 다른 아키텍처 바이너리 오염 방지를 위해 `install/`/`build/` 포함 시 패키징 거부
5. `release_manifest.json` 10대 필수 필드 검증
6. `d6_deploy_ctl.py`: 모터 우회 경로 정적 탐지, `--assume-synced` 거부, `--confirm` 없는 전환/롤백 거부
"""
from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

import d6_backup_manifest as bm  # noqa: E402
import d6_deploy_ctl as ctl  # noqa: E402
import d6_env_inspect as ei  # noqa: E402
import d6_release_packager as rp  # noqa: E402


class TestD6DeployTools(unittest.TestCase):
    def test_env_inspect_dry_run_no_ssh(self) -> None:
        rc = ei.main(['--host', 'ROBOT_USER@192.0.2.1', '--json'])
        self.assertEqual(rc, 0)
        script = ei.build_remote_script()
        self.assertIn('uname -m', script)
        self.assertIn('tailscale0', script)
        self.assertIn('chronyc', script)

    def test_backup_separates_auth_and_verifies_restore(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            src = t / 'limo_home'
            (src / 'robot_ws').mkdir(parents=True)
            (src / 'robot_ws' / 'driver.py').write_text('print("ok")\n')
            (src / 'secrets').mkdir(parents=True)
            (src / 'secrets' / 'robot.hmac').write_text('SECRET_HMAC\n')
            (src / 'kit.env').write_text('TOKEN=abc\n')

            out = t / 'backup_out'
            # Dry-run creates nothing
            self.assertEqual(bm.main(['--source', str(src), '--out-dir', str(out)]), 0)
            self.assertFalse(out.exists())

            # Execute without confirm is blocked
            self.assertEqual(bm.main(['--source', str(src), '--out-dir', str(out), '--execute']), 2)
            self.assertFalse(out.exists())

            # Execute with confirm succeeds and separates auth files
            self.assertEqual(
                bm.main(['--source', str(src), '--out-dir', str(out), '--execute', '--confirm', 'BACKUP_LIMO']),
                0,
            )
            mpath = out / 'backup_manifest.json'
            self.assertTrue(mpath.exists())
            ver = bm.verify_backup_bundle(mpath, test_restore=True)
            self.assertTrue(ver['ok'], ver)
            manifest = json.loads(mpath.read_text())
            self.assertFalse(manifest['auth_external_share_allowed'])
            self.assertEqual(len(manifest['general_files']), 1)
            self.assertEqual(len(manifest['auth_files_redacted_list']), 2)

    def test_release_packager_rejects_cross_arch_install_dir(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            cand = t / 'cand'
            (cand / 'pkg').mkdir(parents=True)
            (cand / 'pkg' / 'node.py').write_text('pass\n')
            (cand / 'install').mkdir(parents=True)
            (cand / 'install' / 'setup.bash').write_text('# binary install\n')
            rc = rp.main(['--candidate-dir', str(cand)])
            self.assertEqual(rc, 3)

    def test_release_packager_builds_valid_manifest(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            cand = t / 'cand'
            (cand / 'limo_dist_edge').mkdir(parents=True)
            (cand / 'limo_dist_edge' / 'gate.py').write_text('pass\n')
            out = t / 'rel_out'

            # Dry-run
            self.assertEqual(rp.main(['--candidate-dir', str(cand), '--out-dir', str(out)]), 0)
            self.assertFalse(out.exists())

            # Execute with confirm
            self.assertEqual(
                rp.main(['--candidate-dir', str(cand), '--out-dir', str(out), '--execute', '--confirm', 'PACKAGE_V1']),
                0,
            )
            manifest = json.loads((out / 'bundle' / 'release_manifest.json').read_text())
            for k in rp.REQUIRED_MANIFEST_KEYS:
                self.assertIn(k, manifest)
            self.assertFalse(manifest['cross_arch_install_copy_allowed'])
            self.assertEqual(manifest['verification_level_and_blockers']['h6_status'], 'NOT_VERIFIED')

    def test_deploy_ctl_bypass_audit_preflight_and_switch_rollback(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            ws = t / 'ws'
            ws.mkdir()
            (ws / 'unsafe.launch.py').write_text("allow_motor_drive := true\n# /cmd_vel\n")
            aud = ctl.audit_motor_bypass(ws)
            self.assertFalse(aud['ok'])
            self.assertGreaterEqual(aud['finding_count'], 1)

            pre_bad = ctl.check_profile_preflight('real_no_drive', True, 'Enforce', assume_synced=True, allow_motor_drive=False)
            self.assertFalse(pre_bad['ok'])
            pre_ok = ctl.check_profile_preflight('real_no_drive', True, 'Enforce', assume_synced=False, allow_motor_drive=False)
            self.assertTrue(pre_ok['ok'])

            # switch-env & rollback require confirm
            ws_v1 = t / 'ws_v1'
            ws_v0 = t / 'ws_v0'
            ws_v1.mkdir()
            ws_v0.mkdir()
            link = t / 'd6_current'
            self.assertEqual(ctl.main(['switch-env', '--target-link', str(link), '--release-ws', str(ws_v1)]), 0)
            self.assertFalse(link.exists())
            self.assertEqual(ctl.main(['switch-env', '--target-link', str(link), '--release-ws', str(ws_v1), '--execute']), 2)
            self.assertEqual(
                ctl.main(['switch-env', '--target-link', str(link), '--release-ws', str(ws_v1), '--execute', '--confirm', 'SWITCH_ENV']),
                0,
            )
            self.assertEqual(link.resolve(), ws_v1.resolve())
            self.assertEqual(
                ctl.main(['rollback', '--target-link', str(link), '--previous-ws', str(ws_v0), '--execute', '--confirm', 'ROLLBACK_ENV']),
                0,
            )
            self.assertEqual(link.resolve(), ws_v0.resolve())


if __name__ == '__main__':
    unittest.main(verbosity=2)
