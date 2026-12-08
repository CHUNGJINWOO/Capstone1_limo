#!/usr/bin/env python3
"""격리 시험: 시연 서버(루프백)에 QR 그림을 만들어 달라고 하고, OpenCV 로 되읽어 링크가 실제로 열리고 폐기되는지 본다.

사용: test_qr_to_limo.py <시연 실행의 runtime 폴더> <관제 포트> <Gateway 포트> <새 출력 폴더(local_data 아래)>
링크·토큰은 출력하지 않는다. LIMO 에 접속하지 않는다(show/hide 는 ROBOT_OK 없이 거부되는지만 확인).
"""
import json
import os
import stat
import subprocess
import sys
import urllib.error
import urllib.request
from pathlib import Path


# 이 노트북의 시스템 OpenCV 는 QR 해독기(QUIRC) 없이 빌드돼 있다. 해독만 QR_PYTHON(해독기가 있는 파이썬)으로 돌린다.
DECODE = 'import sys,cv2; print(cv2.QRCodeDetector().detectAndDecode(cv2.imread(sys.argv[1]))[0])'

TOOL = Path(__file__).resolve().parents[1] / 'ops' / 'qr_to_limo.py'
runtime, port, gw, out = sys.argv[1], sys.argv[2], sys.argv[3], Path(sys.argv[4])
results = []


def check(name, ok, note=''):
    results.append(bool(ok))
    print(('PASS ' if ok else 'FAIL ') + name + (' · ' + note if note else ''))


def run(*args, env=None):
    return subprocess.run([sys.executable, '-B', str(TOOL), *map(str, args)], capture_output=True, text=True, timeout=60,
                          env=dict(os.environ, **(env or {})))


def visitor(token):
    req = urllib.request.Request(f'http://127.0.0.1:{gw}/api/v1/visitor/catalog',
                                 headers={'Authorization': 'Visitor ' + token, 'X-Visitor-Session': 'qrtestsession0123456789'})
    try:
        with urllib.request.urlopen(req, timeout=8) as r:
            return r.status
    except urllib.error.HTTPError as e:
        return e.code


for bad in ('http://127.0.0.1:18751', 'http://localhost', 'https://[::1]', 'http://127.1', 'http://0.0.0.0:80',
            'https://[::ffff:127.0.0.1]', 'ftp://example.test', 'https://example.test/path', 'https://u:p@example.test'):
    r = run('make', '--data', runtime, '--port', port, '--base-url', bad, '--out', out / 'bad')
    check('거부 ' + bad, r.returncode == 2 and not (out / 'bad').exists())

base = 'http://visitor-gateway.test:18751'           # 시험용 이름(.test). 실제로 연결하지 않는다
r = run('make', '--data', runtime, '--port', port, '--base-url', base, '--out', out / 'one', '--hours', '1')
check('make 성공', r.returncode == 0, r.stderr[-120:])
png = out / 'one' / 'visitor_qr.png'
d = subprocess.run([os.environ.get('QR_PYTHON', sys.executable), '-I', '-B', '-c', DECODE, str(png)], capture_output=True, text=True, timeout=60)
text = d.stdout.strip()                               # 링크가 들어 있으므로 출력하지 않는다
check('OpenCV 해독', text.startswith(base + '/') and '#t=' in text)
token = text.split('#t=')[-1]
check('출력에 토큰 없음', token and token not in r.stdout + r.stderr)
check('link.json 에 토큰 없음', token not in (out / 'one' / 'link.json').read_text())
check('PNG 권한 600', stat.S_IMODE(png.stat().st_mode) == 0o600)
check('해독한 링크로 방문자 API 200', visitor(token) == 200)
again = run('make', '--data', runtime, '--port', port, '--base-url', base, '--out', out / 'one')
check('기존 폴더 덮어쓰기 거부', again.returncode != 0)
for verb in ('show', 'hide'):
    r = run(verb, out / 'one', env={'ROBOT_OK': '0'})
    check(verb + ' 는 ROBOT_OK 없이 거부', r.returncode == 2 and 'ROBOT_OK' in r.stderr)
r = run('revoke', out / 'one')
check('revoke 성공', r.returncode == 0)
check('폐기한 링크 401', visitor(token) == 401)
print(f'{sum(results)}/{len(results)}')
sys.exit(0 if all(results) else 1)
