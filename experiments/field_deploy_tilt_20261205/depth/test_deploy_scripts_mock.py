"""Mock ssh/scp tests for the two deploy scripts. No network, no robot.

The fake ssh runs the remote command with bash inside a temporary "robot home", so remote-side failure handling
(set -e, pipefail) is exercised for real. Run: python3 test_deploy_scripts_mock.py
"""
import atexit
import hashlib
import json
import os
import shutil
import subprocess
import tarfile
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
DEPTH = 'experiments/field_deploy_tilt_20261205/depth'
D28 = 'experiments/d28_light_onboard_20261202_L1a0'
FILES = ['perception/light_depth/core.py', 'perception/light_depth/node.py',
         'localization/tilt_filter/tilt_filter_node.py', 'config/nav2_light_nav.yaml']

FAKE_SSH = '''#!/usr/bin/env bash
n=$(( $(cat "$MOCK/ssh_calls" 2>/dev/null || echo 0) + 1 )); echo $n > "$MOCK/ssh_calls"
[ "${MOCK_SSH_FAIL_AT:-0}" = "$n" ] && { echo "ssh: connect to host: Connection timed out" >&2; exit 255; }
cd "$MOCK/robot" && HOME="$MOCK/robot" bash -c "${@: -1}" </dev/null
'''
FAKE_SCP = '''#!/usr/bin/env bash
echo x >> "$MOCK/scp_calls"
[ "${MOCK_SCP_FAIL:-0}" = 1 ] && { echo "scp: lost connection" >&2; exit 1; }
dest="${@: -1}"; src="${@: -2:1}"; cp "$src" "$MOCK/robot/${dest#*:}"
'''


RECORD = []


@atexit.register
def write_record():
    """MOCK_RECORD=<file> keeps, per script run, the exit code, ssh/scp call counts and robot-side changes."""
    if os.environ.get('MOCK_RECORD'):
        Path(os.environ['MOCK_RECORD']).write_text(json.dumps(RECORD, indent=1))


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix='deploy_mock_'))
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.repo, self.mock = self.tmp / 'checkout', self.tmp / 'mock'
        (self.mock / 'bin').mkdir(parents=True)
        (self.mock / 'robot/limo_clean_1202').mkdir(parents=True)
        for name, body in (('ssh', FAKE_SSH), ('scp', FAKE_SCP)):
            path = self.mock / 'bin' / name
            path.write_text(body)
            path.chmod(0o755)
        for rel in (f'{DEPTH}/deploy_depth.sh', f'{D28}/deploy/dec3/env.sh', f'{D28}/deploy/dec3/dec3_deploy_limo.sh'):
            (self.repo / rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(REPO / rel, self.repo / rel)

    def run_script(self, rel, **env):
        full = {'PATH': f'{self.mock}/bin:/usr/bin:/bin', 'HOME': str(self.tmp), 'MOCK': str(self.mock),
                'LIMO': 'tester@mockhost'}
        full.update(env)
        full = {k: v for k, v in full.items() if v is not None}      # LIMO=None means "not set"
        before = self.robot_state()
        # cwd is unrelated to the checkout on purpose
        done = subprocess.run(['bash', str(self.repo / rel)], cwd='/', env=full, capture_output=True, text=True, timeout=60)
        after = self.robot_state()
        self.changes = sorted(k for k in set(before) | set(after) if before.get(k) != after.get(k))
        RECORD.append({'test': self.id().split('.', 1)[1], 'exit': done.returncode, 'ssh': self.calls('ssh_calls'),
                       'scp': self.calls('scp_calls'), 'robot_paths_changed': len(self.changes)})
        return done

    def robot_state(self):
        root = self.mock / 'robot'
        return {str(p.relative_to(root)): (hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else 'dir') for p in root.rglob('*')}

    def calls(self, name):
        path = self.mock / name
        if not path.exists():
            return 0
        return int(path.read_text()) if name == 'ssh_calls' else len(path.read_text().splitlines())

    def reset_calls(self):
        for name in ('ssh_calls', 'scp_calls'):
            (self.mock / name).unlink(missing_ok=True)

    def assert_untouched(self):
        self.assertEqual((self.calls('ssh_calls'), self.calls('scp_calls'), self.changes), (0, 0, []))


# Targets that must be refused before any ssh/scp call. None of them may be echoed into a command.
BAD_TARGETS = (
    '', ' ', 'tester@', '@mockhost', '@', 'tester@@mockhost', 'a@b@mockhost',
    'tester mockhost', 'tester@mock host', ' tester@mockhost', 'tester@mockhost ', 'tester@mockhost\n',
    'tester@mock\nhost', 'tester\t@mockhost',
    'tester@mockhost:/tmp', 'mockhost:22', 'tester:pw@mockhost', 'tester@mock/host', 'ssh://tester@mockhost',
    '[::1]', 'tester@::1', 'tester@mock..host', '.mockhost', 'tester@mockhost-', 'tester,mockhost@x,y',
    '-v', '-oProxyCommand=x', '-l@mockhost', 'tester@-oProxyCommand=x',
    'tester@mockhost;touch pwned', 'tester@$(touch pwned)', 'tester@`id`', 'tester@mockhost|cat', 'tester@mockhost&',
    'tester@mockhost>out', 'tester@*', "tester@'mockhost'", 'tester@mock\\host', 'tester@mockhost#x', '\uc0ac\uc6a9\uc790@mockhost',
    'ROBOT_USER@mockhost', 'tester@TAILSCALE_IP',
)
# Forms that worked before and must keep working: user@host, bare host or ssh alias, IPv4, dotted names.
GOOD_TARGETS = ('tester@mockhost', 'mockhost', 'limo-pro', 'tester@192.0.2.10', 'tester@limo.example.test',
                'first.last@limo.example.test.', 'a_b@limo_pro', 'Tester2@LIMO-01',
                # IPv4 boundaries, and names that merely contain digits
                '198.51.100.255', 'tester@203.0.113.0', 'tester@255.255.255.255', 'tester@0.0.0.0',
                'tester@10.example.test', 'limo01', '192-0-2-10', 'tester@192.0.2.x', 'tester@3limo')
# Numeric-looking hosts that are not a plain dotted-quad IPv4 address.
OUT_OF_RANGE = ('256.0.2.10', '192.256.2.10', '192.0.256.10', '192.0.2.256', '999.999.999.999', '192.0.2.1000')
WRONG_COUNT = ('192', '3232235786', '192.0', '192.0.2', '192.0.2.10.1', '1.2.3.4.5.6')
ODD_FORMS = ('192.0.2.010', '0192.0.2.10', '00.0.0.0', '0xc0.0.2.10', '0xC000020A', '192.0.2.10.', '192.0.2.')
EMPTY_PART = ('', 'tester@', '@192.0.2.10', '@mockhost', '@')


class TargetChecks:
    """Shared by both deploy scripts; `launch(**env)` runs the script under test."""

    def refused(self, done, code=4):
        self.assertEqual(done.returncode, code, repr(done.stdout + done.stderr))
        for word in ('배포 완료', 'DRY:'):
            self.assertNotIn(word, done.stdout)
        self.assert_untouched()

    def test_malformed_targets_are_refused(self):
        for dry in ('0', '1'):
            for target in BAD_TARGETS:
                with self.subTest(target=target, dry_run=dry):
                    self.reset_calls()
                    self.refused(self.launch(LIMO=target, DRY_RUN=dry))

    def refuse_all(self, hosts, users=('', 'tester@')):
        for dry in ('0', '1'):
            for target in (u + h for u in users for h in hosts):
                with self.subTest(target=target, dry_run=dry):
                    self.reset_calls()
                    done = self.launch(LIMO=target, DRY_RUN=dry)
                    self.refused(done)

    def test_ipv4_octet_out_of_range(self):
        self.refuse_all(OUT_OF_RANGE)

    def test_numeric_address_with_wrong_octet_count(self):
        self.refuse_all(WRONG_COUNT)

    def test_numeric_address_in_other_notation(self):
        self.refuse_all(ODD_FORMS)

    def test_empty_user_or_host(self):
        self.refuse_all(EMPTY_PART, users=('',))

    def test_invalid_dry_run_wins_over_bad_address(self):
        for value in ('true', '', '2'):
            self.refused(self.launch(LIMO='256.0.2.10', DRY_RUN=value), 8)

    def test_unset_target_is_refused_on_a_real_run(self):
        self.refused(self.launch(LIMO=None))

    def test_dry_run_preview_without_a_target(self):
        done = self.launch(LIMO=None, DRY_RUN='1')
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertNotIn('배포 완료', done.stdout)
        self.assert_untouched()

    def test_invalid_dry_run_wins_over_bad_target(self):
        self.refused(self.launch(LIMO='tester@', DRY_RUN='yes'), 8)

    def test_supported_target_forms_still_preview(self):
        for target in GOOD_TARGETS:
            with self.subTest(target=target):
                done = self.launch(LIMO=target, DRY_RUN='1')
                self.assertEqual(done.returncode, 0, done.stderr)
                self.assert_untouched()


class DepthDeploy(TargetChecks, Base):
    SCRIPT = f'{DEPTH}/deploy_depth.sh'

    def setUp(self):
        super().setUp()
        self.src = self.mock / 'robot/limo_clean_1202/nav_1205_tilt'
        for rel in FILES:
            (self.src / rel).parent.mkdir(parents=True, exist_ok=True)
            (self.src / rel).write_text('original\n')
        (self.src / 'SHA256SUMS').write_text(''.join(
            f'{hashlib.sha256(b"original" + bytes([10])).hexdigest()}  ./{rel}\n' for rel in FILES))
        self.patch("from pathlib import Path\nPath('perception/light_depth/core.py').write_text('patched\\n')\n")

    def patch(self, body):
        (self.repo / DEPTH / 'patch_depth.py').write_text(body)

    def launch(self, **env):
        return self.run_script(self.SCRIPT, **env)

    def assert_failed(self, done, code):
        self.assertEqual(done.returncode, code, done.stderr)
        self.assertNotIn('배포 완료', done.stdout)

    def test_success(self):
        done = self.run_script(self.SCRIPT)
        self.assertEqual(done.returncode, 0, done.stderr)
        for word in ('HASH_OK', 'SOURCE_UNCHANGED', '배포 완료'):
            self.assertIn(word, done.stdout)

    def test_connection_failure(self):
        self.assert_failed(self.run_script(self.SCRIPT, MOCK_SSH_FAIL_AT='1'), 5)

    def test_source_file_missing_on_robot(self):
        (self.src / FILES[0]).unlink()
        done = self.run_script(self.SCRIPT)
        self.assert_failed(done, 5)
        self.assertFalse((self.mock / 'robot/limo_clean_1202/nav_1205_tilt2').exists())

    def test_transfer_failure(self):
        self.assert_failed(self.run_script(self.SCRIPT, MOCK_SCP_FAIL='1'), 6)

    def test_connection_lost_before_patch(self):
        self.assert_failed(self.run_script(self.SCRIPT, MOCK_SSH_FAIL_AT='2'), 7)

    def test_remote_patch_failure_is_not_reported_as_success(self):
        self.patch('raise SystemExit(1)\n')
        done = self.run_script(self.SCRIPT)
        self.assert_failed(done, 7)
        self.assertNotIn('HASH_OK', done.stdout)

    def test_missing_local_patch_file(self):
        (self.repo / DEPTH / 'patch_depth.py').unlink()
        self.assert_failed(self.run_script(self.SCRIPT), 2)
        self.assertFalse((self.mock / 'ssh_calls').exists())

    def test_placeholder_target(self):
        self.assert_failed(self.run_script(self.SCRIPT, LIMO='ROBOT_USER@TAILSCALE_IP'), 4)
        self.assert_untouched()

    def test_dry_run_touches_nothing(self):
        for target in ('tester@mockhost', 'ROBOT_USER@TAILSCALE_IP'):
            done = self.run_script(self.SCRIPT, DRY_RUN='1', LIMO=target)
            self.assertEqual(done.returncode, 0, done.stderr)
            self.assertIn('DRY_RUN', done.stdout)
            self.assertNotIn('배포 완료', done.stdout)
            self.assert_untouched()

    def test_invalid_dry_run_value_does_not_deploy(self):
        for value in ('true', 'yes', '2', '', ' 1', '1 '):
            self.assert_failed(self.run_script(self.SCRIPT, DRY_RUN=value), 8)
            self.assert_untouched()

    def test_bad_environment(self):
        self.assert_failed(self.run_script(self.SCRIPT, LIMO='-oProxyCommand=x'), 4)
        self.assert_untouched()
        (self.mock / 'bin/scp').unlink()
        (self.mock / 'only').mkdir()
        for tool in ('bash', 'dirname'):
            os.symlink(shutil.which(tool), self.mock / 'only' / tool)
        self.assert_failed(self.run_script(self.SCRIPT, PATH=f'{self.mock}/bin:{self.mock}/only'), 2)
        self.assert_untouched()


class BundleDeploy(TargetChecks, Base):
    SCRIPT = f'{D28}/deploy/dec3/dec3_deploy_limo.sh'

    def make_bundle(self, build_exit=0, good_sums=True):
        stage = self.tmp / 'stage/mockbundle'
        (stage / 'deploy').mkdir(parents=True)
        (stage / 'deploy/build_base.sh').write_text(f'echo building; exit {build_exit}\n')
        (stage / 'deploy/after_build_update_sums.sh').write_text('echo SHA_OK\n')
        digest = hashlib.sha256((stage / 'deploy/build_base.sh').read_bytes()).hexdigest()
        (stage / 'SHA256SUMS').write_text(f'{digest if good_sums else "0" * 64}  deploy/build_base.sh\n')
        tar = self.repo / D28 / 'deploy/dist/mockbundle.tar.gz'
        tar.parent.mkdir(parents=True, exist_ok=True)
        with tarfile.open(tar, 'w:gz') as archive:
            archive.add(stage, arcname='mockbundle')
        return {'BUNDLE': 'mockbundle', 'WANT_SHA': hashlib.sha256(tar.read_bytes()).hexdigest()}

    def launch(self, **env):
        if not hasattr(self, 'bundle'):
            self.bundle = self.make_bundle()
        return self.run_script(self.SCRIPT, **{**self.bundle, **env})

    def check(self, code, bundle=None, **env):
        done = self.run_script(self.SCRIPT, **{**(self.make_bundle() if bundle is None else bundle), **env})
        self.assertEqual(done.returncode, code, done.stdout + done.stderr)
        (self.assertIn if code == 0 else self.assertNotIn)('배포 완료', done.stdout)
        return done

    def test_success(self):
        self.check(0)

    def test_transfer_failure(self):
        self.check(5, MOCK_SCP_FAIL='1')
        self.assertFalse((self.mock / 'ssh_calls').exists())

    def test_connection_failure_after_transfer(self):
        self.check(6, MOCK_SSH_FAIL_AT='1')

    def test_remote_checksum_failure(self):
        self.check(6, bundle=self.make_bundle(good_sums=False))

    def test_build_failure_hidden_by_pipe(self):
        self.check(7, bundle=self.make_bundle(build_exit=1))

    def test_missing_bundle(self):
        self.check(2, bundle={'BUNDLE': 'absent'})

    def test_hash_mismatch(self):
        bundle = self.make_bundle()
        self.check(3, bundle=dict(bundle, WANT_SHA='0' * 64))

    def test_placeholder_target(self):
        self.check(4, LIMO='ROBOT_USER@TAILSCALE_IP')

    def test_dry_run_sends_nothing(self):
        done = self.run_script(self.SCRIPT, DRY_RUN='1', **self.make_bundle())
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertNotIn('배포 완료', done.stdout)
        self.assert_untouched()

    def test_invalid_dry_run_value_does_not_deploy(self):
        bundle = self.make_bundle()
        for value in ('true', 'yes', '2', '', ' 1', '1 '):
            self.check(8, bundle=bundle, DRY_RUN=value)
            self.assert_untouched()

    def test_bad_environment(self):
        bundle = self.make_bundle()
        self.check(4, bundle=bundle, LIMO='-oProxyCommand=x')
        self.assert_untouched()
        self.check(2, bundle=dict(bundle, BUNDLE='x; touch pwned'))
        self.assert_untouched()

    def test_robot_folder_missing(self):
        shutil.rmtree(self.mock / 'robot/limo_clean_1202')
        self.check(5)
        self.assertEqual(self.changes, [])


def _real_run(script_class, target):
    def test(self):
        done = self.launch(LIMO=target)
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)
        self.assertIn('배포 완료', done.stdout)
    return test


for _class in (DepthDeploy, BundleDeploy):
    for _index, _target in enumerate(GOOD_TARGETS[1:], 1):
        setattr(_class, f'test_success_with_target_form_{_index}', _real_run(_class, _target))
del _class      # a leftover class name would be collected and run a second time


if __name__ == '__main__':
    unittest.main()
