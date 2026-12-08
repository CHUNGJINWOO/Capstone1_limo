#!/usr/bin/env python3
"""D6 신규 배포 도구 14종 실패 모드 및 에이전트 계약 호환성 단위·Mock 시험."""
from __future__ import annotations

import json
import os
import sys
import tarfile
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))

import d6_hardened_ops as ops  # noqa: E402


class TestD6HardenedFailures(unittest.TestCase):
    def test_01_backup_disconnect_leaves_no_final_archive(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            src = t / 'src'
            src.mkdir()
            (src / 'a.txt').write_text('hello\n')
            out = t / 'out'
            res = ops.hardened_backup_with_drift_check(src, out, simulate_disconnect=True)
            self.assertFalse(res['ok'])
            self.assertFalse(res['partial_left'])
            self.assertFalse(res['final_created'])

    def test_02_insufficient_disk_space_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            fake_usage = os.statvfs_result((4096, 4096, 100, 1, 1, 0, 0, 0, 0, 255))
            with mock.patch('shutil.disk_usage', return_value=mock.Mock(free=100)):
                res = ops.check_disk_space(t, required_bytes=1024)
            self.assertFalse(res['ok'])
            _ = fake_usage

    def test_03_06_bundle_missing_and_hash_tamper_detected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            b = Path(tmp) / 'bundle'
            (b / 'src').mkdir(parents=True)
            f1 = b / 'src' / 'node.py'
            f1.write_text('v1\n')
            manifest = {'allowed_target_arches': ['aarch64', 'x86_64']}
            mp = b / 'release_manifest.json'
            mp.write_text(json.dumps(manifest))
            (b / 'SHA256SUMS').write_text(f"{ops.sha256_file(f1)}  src/node.py\n{ops.sha256_file(mp)}  release_manifest.json\n")

            self.assertTrue(ops.verify_release_bundle_strict(b, 'aarch64')['ok'])
            # Tamper
            f1.write_text('tampered\n')
            res_t = ops.verify_release_bundle_strict(b, 'aarch64')
            self.assertFalse(res_t['ok'])
            self.assertTrue(any('hash_mismatch' in e for e in res_t['errors']))
            # Missing
            f1.unlink()
            res_m = ops.verify_release_bundle_strict(b, 'aarch64')
            self.assertFalse(res_m['ok'])
            self.assertTrue(any('missing_bundle_file' in e for e in res_m['errors']))

    def test_04_source_modified_during_backup_aborts(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            src = t / 'src'
            src.mkdir()
            f1 = src / 'live.log'
            f1.write_text('initial\n')
            out = t / 'out'
            res = ops.hardened_backup_with_drift_check(
                src, out, simulate_mutate_fn=lambda p: p.write_text('mutated_mid_backup\n')
            )
            self.assertFalse(res['ok'])
            self.assertIn('source_modified_during_backup', res['reason'])
            self.assertFalse(res['final_created'])

    def test_05_13_safe_tar_blocks_traversal_and_symlink_escape(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            tar_p = t / 'evil.tar.gz'
            outside = t / 'outside.txt'
            outside.write_text('secret\n')
            sym = t / 'link_out'
            sym.symlink_to(outside)
            with tarfile.open(tar_p, 'w:gz') as tf:
                tf.add(sym, arcname='bad_sym')
            dest = t / 'extract'
            dest.mkdir()
            errs = ops.safe_tar_extract(tar_p, dest)
            self.assertTrue(any('link_member_blocked' in e for e in errs))

            # Also check source tree symlink escape detector
            src = t / 'bundle_src'
            src.mkdir()
            (src / 'escape').symlink_to('/etc/passwd')
            v = ops.validate_no_symlink_or_traversal(src)
            self.assertTrue(any('symlink_escape' in e for e in v))

    def test_07_cross_arch_elf_binary_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            b = Path(tmp) / 'bundle'
            (b / 'src').mkdir(parents=True)
            elf = b / 'src' / 'fake_x86.so'
            # Minimal 20-byte ELF header with e_machine = 0x003E (x86_64)
            hdr = b'\x7fELF' + b'\x02\x01\x01' + b'\x00' * 9 + b'\x03\x00' + b'\x3e\x00'
            elf.write_bytes(hdr)
            mp = b / 'release_manifest.json'
            mp.write_text(json.dumps({'allowed_target_arches': ['aarch64']}))
            (b / 'SHA256SUMS').write_text(f"{ops.sha256_file(elf)}  src/fake_x86.so\n{ops.sha256_file(mp)}  release_manifest.json\n")
            res = ops.verify_release_bundle_strict(b, 'aarch64')
            self.assertFalse(res['ok'])
            self.assertTrue(any('cross_arch_elf' in e for e in res['errors']))

    def test_08_build_failure_leaves_current_link_untouched(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            ws_old = t / 'ws_old'
            ws_new = t / 'ws_new'
            ws_old.mkdir()
            ws_new.mkdir()
            cur = t / 'd6_current'
            cur.symlink_to(ws_old)
            res = ops.guarded_build_and_switch(cur, ws_new, build_ok=False, execute=True)
            self.assertFalse(res['ok'])
            self.assertEqual(cur.resolve(), ws_old.resolve())

    def test_10_legacy_ros2_overlay_contamination_detected(self) -> None:
        dirty = {'AMENT_PREFIX_PATH': '/home/ROBOT_USER/Capstone1_limo/mc_trial_ws/install:/opt/ros/humble'}
        clean = {'AMENT_PREFIX_PATH': '/home/ROBOT_USER/d6_v1_releases/rc1/ws/install:/opt/ros/humble'}
        self.assertFalse(ops.check_clean_ros_env(dirty)['ok'])
        self.assertTrue(ops.check_clean_ros_env(clean)['ok'])

    def test_11_12_rollback_forces_motor_drive_locked(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            ws_v1 = t / 'ws_v1'
            ws_v0 = t / 'ws_v0'
            ws_v1.mkdir()
            ws_v0.mkdir()
            cur = t / 'd6_current'
            cur.symlink_to(ws_v1)
            lock_file = t / 'state' / 'rollback_lock.json'
            res = ops.hardened_rollback_with_lock(cur, ws_v0, lock_file, execute=True, confirm='ROLLBACK_ENV')
            self.assertTrue(res['ok'])
            self.assertEqual(cur.resolve(), ws_v0.resolve())
            self.assertTrue(res['post_rollback_locked'])
            self.assertFalse(res['allow_motor_drive'])
            self.assertEqual(res['forced_profile'], 'real_no_drive')
            self.assertFalse(res['auto_resume_allowed'])

    def test_14_secret_leak_in_general_logs_detected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            logs = Path(tmp) / 'logs'
            logs.mkdir()
            (logs / 'central.log').write_text('normal startup\nhmac_key=0123456789abcdef0123456789abcdef\n')
            res = ops.scan_logs_for_secrets(logs)
            self.assertFalse(res['ok'])
            self.assertEqual(res['findings'][0]['rule'], 'hmac_or_token_assign')

    def test_codex_p0_1_and_r12_gate_contract_compat(self) -> None:
        sample_p0_1 = {
            'contract_version': 'gate-status/1.2-sim',
            'status_seq': 1,
            'published_mono_ns': 12345,
            'host_boot_id': 'abc',
            'gate_boot_id': 'def',
            'safety_state': 'NORMAL',
            'not_ready': [],
        }
        self.assertTrue(ops.validate_gate_contract_compat(sample_p0_1, ['require_operator_unlatch'], mode='deployed_p0_1')['ok'])
        self.assertFalse(ops.validate_gate_contract_compat(sample_p0_1, ['input_writer_status_topic'], mode='r12_full')['ok'])
        self.assertTrue(
            ops.validate_gate_contract_compat(
                sample_p0_1, ['reset_input_peer_topic', 'require_operator_unlatch', 'exclusive_cmd_vel_topic'], mode='r12_full'
            )['ok']
        )


if __name__ == '__main__':
    unittest.main(verbosity=2)
