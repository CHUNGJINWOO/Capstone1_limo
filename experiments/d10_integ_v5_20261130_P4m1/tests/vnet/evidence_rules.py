"""원자료 필수 증거 규칙. 보존 도구(preserve_raw.py)와 독립 검증 도구(analysis/verify_raw.py)가 **같은 규칙**을 쓴다.

원칙: 필수 증거가 없거나, 보관본이 기록과 다르거나, 인증 자료가 섞였거나, 권한이 열려 있으면 보존 실패다. 보존 실패인 실행의 임시 폴더는
지우지 않는다(원본이 남아 있어야 사람이 확인할 수 있다). 시험 판정(PASS/FAIL)과는 별개다.
주의: 일찍 실패해 증거가 만들어지지 않은 실행도 '필수 증거 누락'이며 임시 폴더(시험 키 포함)가 남는다. 정리는 별도 승인으로 한다.
"""
import hashlib
import struct
from fnmatch import fnmatch

# 종류별 필수 파일(보관본의 '<번호>_<종류>/' 아래 상대 경로, fnmatch 형식)
REQUIRED = {'ipc': ('link.pcap',), 'fleet': ('data/fleet.db', 'agent_state/*_commands.json')}
# 시험별 증거 계약(실행 전에 정해진다): Fleet·Agent를 띄우지만 설계상 Fleet에 명령을 보내지 않는 시나리오. 이 시나리오만 Agent 명령 저널을
# 요구하지 않는다. 근거: driver.scen_func_with_fleet('임무·arm 요청은 Fleet을 거치지 않는다'). 이 파일은 시험 입력 해시에 들어가며
# 실행 뒤에 예외를 더하지 않는다. 시나리오를 읽지 못하면 예외 없이 모두 요구한다.
NO_FLEET_COMMAND_SCENARIOS = frozenset({'func'})
CREDENTIAL_MARKS = ('secrets/', 'auth.json', '.token', '.hmac', '.key', '.pem', '.p7s')


def run_scenario(run_dir):
    """실행기가 시작할 때 <실행 폴더>/env.txt 첫 줄에 기록한 시나리오 이름. 없거나 실행 이름이 다르면 None(가장 엄격하게)."""
    try:
        first = (run_dir / 'env.txt').read_text(errors='replace').split('\n', 1)[0]
    except OSError:
        return None
    fields = dict(x.split('=', 1) for x in first.split() if '=' in x)
    return fields.get('scen') if fields.get('run') == run_dir.name else None


def required_for(kind, scenario):
    patterns = REQUIRED.get(kind, ())
    if kind == 'fleet' and scenario in NO_FLEET_COMMAND_SCENARIOS:
        patterns = tuple(p for p in patterns if 'agent_state' not in p)
    return patterns


def under_kind(name, kind):
    """'03_fleet/data/fleet.db' → 종류가 맞으면 'data/fleet.db', 아니면 None."""
    head, _, rest = name.partition('/')
    return rest if head.partition('_')[2] == kind and rest else None


def missing_required(scenario, kinds, names):
    out = []
    for kind in sorted(kinds):
        rels = [r for r in (under_kind(n, kind) for n in names) if r]
        out += ['REQUIRED_EVIDENCE_MISSING:%s/%s' % (kind, p) for p in required_for(kind, scenario) if not any(fnmatch(r, p) for r in rels)]
    return out


def pcap_records(path):
    """(레코드 수, 끝이 잘렸는가). 머리글만 읽는다."""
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


def file_sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def evidence_problems(archive, scenario, kinds, files):
    """보관본을 다시 읽어 확인한다. files = [{'path', 'bytes', 'sha256'}]. 문제 목록(비면 통과)."""
    problems = []
    names = [f['path'] for f in files]
    for f in files:
        p = archive / f['path']
        if not p.is_file() or p.stat().st_size != f['bytes'] or file_sha(p) != f['sha256']:
            problems.append('ARCHIVE_MISMATCH:%s' % f['path'])
    problems += missing_required(scenario, kinds, names)
    for n in names:
        if under_kind(n, 'ipc') == 'link.pcap' and (archive / n).is_file() and pcap_records(archive / n)[0] <= 0:
            problems.append('PCAP_EMPTY_OR_INVALID:%s' % n)
        if any(m in n for m in CREDENTIAL_MARKS):
            problems.append('CREDENTIAL_LIKE_FILE_ARCHIVED:%s' % n)
    if archive.is_dir():
        loose = [str(p) for p in [archive, *archive.rglob('*')] if p.stat().st_mode & 0o077]
        problems += ['PERMISSION_TOO_OPEN:%s' % p for p in loose[:3]]
    else:
        problems.append('ARCHIVE_MISSING')
    return problems
