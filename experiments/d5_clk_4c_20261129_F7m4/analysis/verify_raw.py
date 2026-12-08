"""보존 도구와 독립된 읽기 전용 대조. 보존본의 내용은 출력하지 않는다(이름·크기·개수·해시 일치만).
사용: verify_raw.py <실행 폴더>...   확인: 상태 OK, 파일별 SHA-256 재계산, 필수 3종(패킷·DB·저널), 패킷 기록 구조, 인증 파일 미보관,
권한(그룹·타인 접근 불가), 기록된 임시 폴더가 지워졌는지."""
import hashlib
import json
import struct
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
rc = 0


def pcap_records(path):
    """(레코드 수, 끝이 잘렸는가). 머리글만 읽고 내용은 보지 않는다."""
    size, n = path.stat().st_size, 0
    with open(path, 'rb') as f:
        if f.read(4) != b'\xd4\xc3\xb2\xa1':
            return -1, True
        f.seek(24)
        pos = 24
        while pos + 16 <= size:
            _, _, incl, _ = struct.unpack('<IIII', f.read(16))
            pos += 16 + incl
            if pos > size:
                return n, True
            f.seek(pos)
            n += 1
    return n, pos != size


for arg in sys.argv[1:]:
    run = Path(arg)
    problems = []
    try:
        m = json.loads((run / 'raw_evidence.json').read_text())
    except (OSError, ValueError) as exc:
        print(run.name, 'FAIL no raw_evidence.json', type(exc).__name__)
        rc = 1
        continue
    arch = REPO / m['archive']
    if m['status'] != 'OK':
        problems.append('status=%s %s' % (m['status'], m['problems'][:3]))
    for f in m['files']:
        p = arch / f['path']
        if not p.is_file() or p.stat().st_size != f['bytes'] or hashlib.sha256(p.read_bytes()).hexdigest() != f['sha256']:
            problems.append('hash/size mismatch %s' % f['path'])
    names = [f['path'] for f in m['files']]
    kinds = {t['kind'] for t in m['temp_directories']}
    pcaps = [n for n in names if n.endswith('link.pcap')]
    rec = pcap_records(arch / pcaps[0]) if pcaps else (0, True)
    if not pcaps or rec[0] <= 0:
        problems.append('pcap missing or empty')
    has_db = any(n.endswith('data/fleet.db') for n in names)
    has_journal = any(n.endswith('_commands.json') and 'agent_state' in n for n in names)
    # func 시험은 Fleet에 명령을 보내지 않아 Agent 저널이 만들어지지 않는 것이 정상이다(그 시험만 저널을 요구하지 않는다).
    need_journal = not run.name.endswith('func-shm')
    if 'fleet' in kinds and not (has_db and (has_journal or not need_journal)):
        problems.append('fleet db=%s journal=%s' % (has_db, has_journal))
    bad = [n for n in names if any(x in n for x in ('secrets/', 'auth.json', '.token', '.hmac', '.key', '.pem', '.p7s'))]
    if bad:
        problems.append('credential-like file archived %s' % bad[:3])
    loose = [str(p.relative_to(arch)) for p in [arch, *arch.rglob('*')] if p.stat().st_mode & 0o077]
    if loose:
        problems.append('permission too open %s' % loose[:3])
    left = [t['path'] for t in m['temp_directories'] if Path(t['path']).exists()]
    if left or any(t['action'] != 'deleted' for t in m['temp_directories']):
        problems.append('temp not deleted %s %s' % (left, sorted({t['action'] for t in m['temp_directories']})))
    print('%-18s %s test_rc=%s files=%d bytes=%d pcap_records=%d truncated=%s fleet_db=%s journal=%s db_check=%s excluded=%d temps=%s' % (
        run.name, 'OK' if not problems else 'FAIL', m['test_rc'], len(names), sum(f['bytes'] for f in m['files']), rec[0], rec[1],
        has_db, has_journal, sorted({str(v) for v in m['database_integrity_on_copy'].values()}), len(m['excluded']),
        sorted(t['kind'] for t in m['temp_directories'])))
    for p in problems:
        print('    ' + p)
    rc |= bool(problems)
sys.exit(rc)
