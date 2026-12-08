"""원자료 보존·검증 규칙의 단위 시험(ROS 불필요). 필수 증거 누락·검증 불일치면 임시 폴더를 지우지 않는지 본다.
실행: python3 -s -B tests/test_preserve_rules.py — **격리 mount namespace의 tmpfs /tmp에서** 돌린다(임시 파일을 만들고 지우며,
그 범위가 호스트에 남지 않게). preserve_raw는 D5_RAW_TEMP_ROOT가 있으면 어떤 경우에도 지우지 않으므로, 삭제 결정은 별도 시험에서
shutil.rmtree를 가로채 확인한다."""
import hashlib
import json
import os
import struct
import sys
import tempfile
import unittest
import uuid
from pathlib import Path
from unittest import mock

VNET = Path(__file__).resolve().parent / 'vnet'
sys.path.insert(0, str(VNET))
import evidence_rules as rules  # noqa: E402
import preserve_raw             # noqa: E402

PCAP = b'\xd4\xc3\xb2\xa1' + b'\x00' * 20 + struct.pack('<IIII', 0, 0, 4, 4) + b'abcd'


def archive(root, files):
    out = []
    for rel, data in files.items():
        p = root / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(data)
        os.chmod(p, 0o600)
        out.append({'path': rel, 'bytes': len(data), 'sha256': hashlib.sha256(data).hexdigest()})
    for d in [root, *[x for x in root.rglob('*') if x.is_dir()]]:
        os.chmod(d, 0o700)
    return out


GOOD = {'00_ipc/link.pcap': PCAP, '03_fleet/data/fleet.db': b'db', '03_fleet/agent_state/limo_commands.json': b'{}'}


class Rules(unittest.TestCase):
    def setUp(self):
        self.t = tempfile.TemporaryDirectory()
        self.addCleanup(self.t.cleanup)
        self.root = Path(self.t.name) / 'a'

    def problems(self, files, scenario='recover', edit=None):
        recorded = archive(self.root, files)
        if edit:
            edit()
        return rules.evidence_problems(self.root, scenario, {'ipc', 'fleet'}, recorded)

    def test_complete_archive_passes(self):
        self.assertEqual(self.problems(GOOD), [])

    def test_missing_journal_is_failure(self):
        got = self.problems({k: v for k, v in GOOD.items() if 'agent_state' not in k})
        self.assertEqual(got, ['REQUIRED_EVIDENCE_MISSING:fleet/agent_state/*_commands.json'])

    def test_contract_scenario_without_fleet_commands_needs_no_journal(self):
        self.assertEqual(self.problems({k: v for k, v in GOOD.items() if 'agent_state' not in k}, scenario='func'), [])

    def test_unknown_scenario_is_strict(self):
        got = self.problems({k: v for k, v in GOOD.items() if 'agent_state' not in k}, scenario=None)
        self.assertEqual(got, ['REQUIRED_EVIDENCE_MISSING:fleet/agent_state/*_commands.json'])

    def test_scenario_comes_from_start_record_not_run_name(self):
        run = Path(self.t.name) / 'x-func-shm'
        run.mkdir()
        self.assertIsNone(rules.run_scenario(run))
        (run / 'env.txt').write_text('run=x-func-shm scen=recover netem=none\n')
        self.assertEqual(rules.run_scenario(run), 'recover')
        (run / 'env.txt').write_text('run=other scen=func netem=none\n')
        self.assertIsNone(rules.run_scenario(run))

    def test_changed_archive_is_failure(self):
        got = self.problems(GOOD, edit=lambda: (self.root / '03_fleet/data/fleet.db').write_bytes(b'DB'))
        self.assertIn('ARCHIVE_MISMATCH:03_fleet/data/fleet.db', got)

    def test_header_only_capture_is_failure(self):
        got = self.problems({**GOOD, '00_ipc/link.pcap': PCAP[:24]})
        self.assertIn('PCAP_EMPTY_OR_INVALID:00_ipc/link.pcap', got)

    def test_credential_file_is_failure(self):
        got = self.problems({**GOOD, '03_fleet/data/x.token': b't'})
        self.assertTrue(any(p.startswith('CREDENTIAL_LIKE_FILE_ARCHIVED') for p in got))


class Deletion(unittest.TestCase):
    """preserve_raw.main이 실패한 보존에서 rmtree를 부르지 않는지(삭제 함수는 가로채 실제로 지우지 않는다)."""

    def run_main(self, journal):
        t = tempfile.TemporaryDirectory()
        self.addCleanup(t.cleanup)
        base = Path(t.name)
        out, dest = base / 'runs' / 'r1', base / 'raw'
        out.mkdir(parents=True)
        (out / 'env.txt').write_text('run=r1 scen=recover netem=none\n')
        # 이름 형식은 보존 도구의 검사와 같아야 한다(ipc: 6자, fleet: 파이썬 기본 8자).
        ipc = Path('/tmp/d5ipc-' + uuid.uuid4().hex[:6])
        ipc.mkdir(mode=0o700)
        fleet = Path(tempfile.mkdtemp(prefix='d5fleet-', dir='/tmp'))
        (ipc / 'link.pcap').write_bytes(PCAP)
        (fleet / 'data').mkdir()
        import sqlite3
        sqlite3.connect(fleet / 'data/fleet.db').execute('CREATE TABLE t(x)').connection.close()
        if journal:
            (fleet / 'agent_state').mkdir()
            (fleet / 'agent_state/limo_commands.json').write_text('{}')
        (out / 'tmp_paths.tsv').write_text('ipc\t%s\nfleet\t%s\n' % (ipc, fleet))
        removed = []
        with mock.patch.object(preserve_raw.shutil, 'rmtree', lambda p, *a, **k: removed.append(str(p))), \
                mock.patch.object(preserve_raw.subprocess, 'run', lambda *a, **k: mock.Mock(returncode=0)), \
                mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop('D5_RAW_TEMP_ROOT', None)
            rc = preserve_raw.main([str(out), str(dest), '--repo', str(base)])
        record = json.loads((out / 'raw_evidence.json').read_text())
        return rc, removed, record, (ipc, fleet)

    def test_missing_evidence_keeps_every_temp_directory(self):
        rc, removed, record, dirs = self.run_main(journal=False)
        self.assertEqual((rc, removed, record['status']), (76, [], 'FAILED'))
        self.assertEqual({t['action'] for t in record['temp_directories']}, {'kept'})
        self.assertTrue(all(d.is_dir() for d in dirs))

    def test_complete_evidence_requests_deletion(self):
        rc, removed, record, dirs = self.run_main(journal=True)
        self.assertEqual((rc, record['status']), (0, 'OK'))
        self.assertEqual(sorted(removed), sorted(str(d) for d in dirs))


if __name__ == '__main__':
    unittest.main(verbosity=1)
