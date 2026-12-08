"""preserve_raw.py의 오프라인 확인. 새 임시 폴더에 가짜 임시 폴더·DB·토큰을 만들고 '검증 모드'(D5_RAW_TEMP_ROOT: 절대 삭제하지
않음)로 부른다. 이 시험은 아무것도 지우지 않으며, 실제 삭제 경로·실행기 연결·git 검사는 확인하지 않는다.
사용: preserve_raw_offline_test.py <preserve_raw.py> <작업 상위 폴더>"""
import hashlib
import json
import os
import socket
import sqlite3
import subprocess
import sys
import tempfile
from pathlib import Path

TOOL, PARENT = Path(sys.argv[1]).resolve(), sys.argv[2]
WORK = Path(tempfile.mkdtemp(prefix='pr-', dir=PARENT))
results = []


def tree_hash(p):
    return {str(f.relative_to(p)): hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(p.rglob('*')) if f.is_file()}


def case(name, mutate=None, expect='OK', problem=None, keep_wal=True):
    c = WORK / name
    root, out, dest = c / 'tmp', c / 'run' / name, c / 'archive'
    ipc, sec, clk, fleet = root / 'd5ipc-AbC123', root / 'd5sec-AbC123', root / 'd5clk-AbC123', root / 'd5fleet-abc_1234'
    for p in (ipc, sec, clk, fleet / 'data', fleet / 'secrets', fleet / 'agent_state', out):
        p.mkdir(parents=True)
    (ipc / 'link.pcap').write_bytes(b'\xd4\xc3\xb2\xa1' + bytes(20) + os.urandom(4096))
    s = socket.socket(socket.AF_UNIX)
    here = os.getcwd(); os.chdir(ipc); s.bind('s'); os.chdir(here)
    (sec / 'ca.key.pem').write_text('test-key')
    (clk / 'limo-01.hmac').write_bytes(os.urandom(48))
    token = 'tok-' + os.urandom(24).hex()
    (fleet / 'secrets/admin.token').write_text(token + '\n')
    (fleet / 'data/auth.json').write_text(json.dumps({'tokens': [{'sha256': 'x'}]}))
    (fleet / 'agent_state/limo_commands.json').write_text(json.dumps({'version': 2, 'commands': {}}))
    con = sqlite3.connect(fleet / 'data/fleet.db', isolation_level=None)
    con.execute('PRAGMA journal_mode=WAL')
    con.execute('CREATE TABLE events(i INTEGER, m TEXT)')
    con.executemany('INSERT INTO events VALUES(?,?)', [(i, 'e' * 100) for i in range(500)])
    if not keep_wal:
        con.close()
    (out / 'tmp_paths.tsv').write_text(''.join('%s\t%s\n' % x for x in (('ipc', ipc), ('sec', sec), ('clk', clk), ('fleet', fleet))))
    if mutate:
        mutate(dict(c=c, root=root, out=out, dest=dest, ipc=ipc, fleet=fleet, con=con, token=token))
    before = tree_hash(root)
    p = subprocess.run([sys.executable, '-I', '-B', str(TOOL), str(out), str(dest), '--repo', str(c), '--test-rc', '1'],
                       env=dict(os.environ, D5_RAW_TEMP_ROOT=str(root)), capture_output=True, text=True, timeout=60)
    unchanged = tree_hash(root) == before
    man = json.loads((out / 'raw_evidence.json').read_text()) if (out / 'raw_evidence.json').exists() else {}
    kept = all(t['action'] == 'kept' for t in man.get('temp_directories', [])) and ipc.exists() and fleet.exists()
    ok = (man.get('status') == expect and (p.returncode == 0) == (expect == 'OK') and unchanged and kept
          and (problem is None or any(problem in x for x in man.get('problems', []))))
    detail = {'status': man.get('status'), 'rc': p.returncode, 'originals_unchanged': unchanged, 'temp_kept': kept,
              'problems': man.get('problems', [])[:3]}
    if expect == 'OK' and man:
        arch = dest / name
        names = [f['path'] for f in man['files']]
        extra = {
            'pcap_db_wal_journal_preserved': all(any(n.endswith(x) for n in names) for x in ('link.pcap', 'data/fleet.db', 'agent_state/limo_commands.json'))
                                             and (not keep_wal or any(n.endswith('fleet.db-wal') for n in names)),
            'sha_matches': all(hashlib.sha256((arch / f['path']).read_bytes()).hexdigest() == f['sha256'] for f in man['files']),
            'no_credentials_archived': not any(x in n for n in names for x in ('secrets', 'auth.json', '.token', '.hmac', '.key', '.pem')),
            'token_absent': not any(token.encode() in f.read_bytes() for f in arch.rglob('*') if f.is_file()),
            'modes_private': all((f.stat().st_mode & 0o077) == 0 for f in [arch, *arch.rglob('*')]),
            'db_copy_integrity': list(man['database_integrity_on_copy'].values()) == [['ok']]}
        detail.update(extra)
        ok = ok and all(extra.values())
    results.append(ok)
    print('PASS' if ok else 'FAIL', name, json.dumps(detail, ensure_ascii=False)[:520])


def corrupt(x):
    x['con'].close()
    p = x['fleet'] / 'data/fleet.db'
    b = bytearray(p.read_bytes()); b[4096:8192] = os.urandom(4096); p.write_bytes(bytes(b))


case('ok_with_wal')
case('ok_clean_close', keep_wal=False)
case('missing_pcap', lambda x: (x['ipc'] / 'link.pcap').write_bytes(b''), 'FAILED', 'REQUIRED_EVIDENCE_MISSING')
case('token_in_db', lambda x: x['con'].execute('INSERT INTO events VALUES(1,?)', (x['token'],)), 'FAILED', 'PLAINTEXT_TOKEN')
case('corrupt_db', corrupt, 'FAILED', 'DB_INTEGRITY')
case('destination_exists', lambda x: (x['dest'] / x['out'].name).mkdir(parents=True), 'FAILED', 'PRESERVE_ERROR')
case('foreign_path_record', lambda x: (x['out'] / 'tmp_paths.tsv').open('a').write('ipc\t/etc\n'), 'FAILED', 'INVALID_TEMP_RECORD')
case('no_record', lambda x: (x['out'] / 'tmp_paths.tsv').write_text(''), 'FAILED', 'NO_IPC_DIRECTORY_RECORDED')
print('SUMMARY pass=%d fail=%d work=%s' % (sum(results), len(results) - sum(results), WORK))
sys.exit(0 if all(results) else 1)
