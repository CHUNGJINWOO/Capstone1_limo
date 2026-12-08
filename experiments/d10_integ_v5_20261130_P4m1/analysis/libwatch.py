"""[관측 전용] 시험 실행 중인 프로세스가 **실제로 적재한** DDS·RMW 라이브러리를 읽는다. 신호를 보내지 않고 아무것도 바꾸지 않는다.

사용: libwatch.py <run id> <결과 파일> <중지 파일>   — 중지 파일이 생기거나 600 s가 지나면 끝낸다.
대상: 명령줄이 수신부·central_net·시계 보고기인 프로세스 중 환경의 D5_RUN이 이 실행인 것. 환경에서는 정해 둔 몇 항목만 읽어 남긴다.
판정: libfastrtps 파일 이름이 2.6.12이고, 적재된 rmw_fastrtps 라이브러리를 소유한 패키지 판본이 6.2.11이며, 다른 RMW 구현이 없어야 한다.
"""
import hashlib
import json
import os
import subprocess
import sys
import time

KEEP_ENV = ('RMW_IMPLEMENTATION', 'ROS_SECURITY_ENABLE', 'ROS_SECURITY_STRATEGY', 'ROS_SECURITY_ENCLAVE_OVERRIDE')
INTEREST = ('libfastrtps', 'librmw_', 'libfastcdr')
ROLES = ('ingest', 'central_net', 'reporter')


def role_of(argv):
    if not argv or os.path.basename(argv[0]) in ('bash', 'sh', 'env', 'nsenter', 'timeout', 'taskset'):
        return None
    if os.path.basename(argv[0]) == 'clock_ingest_node':
        return 'ingest'
    if any(a.endswith('/spawn_clock_pair.py') for a in argv):
        return None
    if any(a.endswith('/central_net.py') for a in argv):
        return 'central_net'
    if any(a.endswith('/edge_clock_reporter.py') for a in argv):
        return 'reporter'
    return None


def scan(run_id, seen):
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open('/proc/%s/cmdline' % pid, 'rb') as f:
                argv = [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
            role = role_of(argv)
            if role is None:
                continue
            with open('/proc/%s/environ' % pid, 'rb') as f:
                env = dict(x.decode(errors='replace').split('=', 1) for x in f.read().split(b'\0') if b'=' in x)
            if env.get('D5_RUN') != run_id:
                continue
            with open('/proc/%s/maps' % pid) as f:
                libs = {line.split()[-1] for line in f if any(k in line for k in INTEREST)}
        except OSError:
            continue
        item = seen.setdefault('%s:%s' % (role, pid), {'role': role, 'pid': int(pid), 'libs': set(), 'first_wall': time.time(),
                                                         'env': {k: env.get(k) for k in KEEP_ENV}})
        item['libs'] |= libs
        item['last_wall'] = time.time()


def describe(path):
    try:
        with open(path, 'rb') as f:
            digest = hashlib.sha256(f.read()).hexdigest()[:16]
    except OSError:
        digest = 'unreadable'
    owner = subprocess.run(['dpkg', '-S', path], capture_output=True, text=True).stdout.split(':')[0].strip()
    version = subprocess.run(['dpkg-query', '-W', '-f=${Version}', owner], capture_output=True, text=True).stdout if owner else ''
    return {'sha256_16': digest, 'package': owner or None, 'version': version or None}


def judge(process, info):
    names = {os.path.basename(p): p for p in process['libs']}
    problems = []
    fast = sorted(n for n in names if n.startswith('libfastrtps.so'))
    if fast != ['libfastrtps.so.2.6.12']:
        problems.append('fastrtps=%s' % fast)
    for lib, package in (('librmw_fastrtps_cpp.so', 'ros-humble-rmw-fastrtps-cpp'),
                         ('librmw_fastrtps_shared_cpp.so', 'ros-humble-rmw-fastrtps-shared-cpp')):
        d = info.get(names.get(lib, ''), {})
        if d.get('package') != package or not str(d.get('version') or '').startswith('6.2.11'):
            problems.append('%s=%s/%s' % (lib, d.get('package'), d.get('version')))
    other = sorted(n for n in names if n.startswith(('librmw_cyclonedds', 'librmw_connext', 'librmw_gurumdds')))
    if other:
        problems.append('other rmw %s' % other)
    return problems


def main(run_id, out, stop):
    seen, end = {}, time.monotonic() + 600
    while not os.path.exists(stop) and time.monotonic() < end:
        scan(run_id, seen)
        time.sleep(0.25)
    paths = sorted({p for s in seen.values() for p in s['libs']})
    info = {p: describe(p) for p in paths}
    processes = []
    for s in sorted(seen.values(), key=lambda s: (s['role'], s['first_wall'])):
        loaded = any('libfastrtps' in p for p in s['libs'])
        processes.append({**s, 'libs': sorted(s['libs']), 'problems': judge(s, info) if loaded else ['no fastrtps mapping observed']})
    result = {'run': run_id, 'roles_seen': sorted({p['role'] for p in processes}), 'processes': processes, 'libraries': info}
    result['pass'] = set(result['roles_seen']) == set(ROLES) and all(not p['problems'] for p in processes)
    with open(out, 'x') as f:
        json.dump(result, f, indent=1)
    print('LIBWATCH run=%s roles=%s pass=%s' % (run_id, result['roles_seen'], result['pass']))


if __name__ == '__main__':
    main(*sys.argv[1:4])
