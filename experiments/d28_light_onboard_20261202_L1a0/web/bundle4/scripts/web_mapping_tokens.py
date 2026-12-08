#!/usr/bin/env python3
"""[온보드 맵핑 웹] 최소 권한 토큰 발급·만료·폐기(web_ro_tokens.py의 방식, operator 추가). 값은 어디에도 출력하지 않는다.

사용: web_mapping_tokens.py issue  <새 폴더> <robot_id> <유효시간(분)>
      web_mapping_tokens.py revoke <폴더>               # 모든 토큰 즉시 폐기(auth.json을 빈 목록으로)
      web_mapping_tokens.py expire <폴더>               # 만료 시각까지 기다렸다가 revoke
만드는 것: viewer(조회), operator(Lease·맵핑 명령·지도 등록·비상정지 요청), agent-<robot>(로봇 보고). admin은 만들지 않는다.
operator는 조회 전용을 넘는 권한이므로 발급은 사용자 승인 뒤에 한다. 서버에 만료 기능이 없어 expire를 따로 띄워 둬야 만료된다.
"""
import hashlib
import json
import os
import secrets
import sys
import time
from pathlib import Path


def write_private(path, text):
    tmp = str(path) + '.new'
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, 'w') as f:
        f.write(text)
    os.replace(tmp, path)


def revoke(root):
    write_private(root / 'data/auth.json', json.dumps({'tokens': [], 'revoked_at': time.time()}, indent=1))
    print('revoked: auth.json has 0 tokens', time.strftime('%F %T'))


def main():
    cmd, root = sys.argv[1], Path(sys.argv[2]).expanduser()
    if cmd == 'issue':
        robot, minutes = sys.argv[3], float(sys.argv[4])
        assert 1 <= minutes <= 720, '유효시간은 1~720분'
        os.umask(0o077)
        root.mkdir(parents=True, exist_ok=False)
        (root / 'data').mkdir()
        (root / 'secrets').mkdir()
        entries = []
        for name, role, rid in (('viewer', 'viewer', None), ('operator', 'operator', None), (f'agent-{robot}', 'agent', robot)):
            tok = secrets.token_urlsafe(32)
            entries.append({'name': name, 'role': role, 'robot_id': rid, 'sha256': hashlib.sha256(tok.encode()).hexdigest()})
            write_private(root / f'secrets/{name}.token', tok + '\n')
        exp = time.time() + minutes * 60
        write_private(root / 'data/auth.json', json.dumps({'tokens': entries}, indent=1))
        write_private(root / 'expires_at', str(int(exp)) + '\n')
        print('issued roles:', [e['role'] for e in entries], 'expires', time.strftime('%F %T', time.localtime(exp)), 'dir', root)
    elif cmd == 'revoke':
        revoke(root)
    elif cmd == 'expire':
        exp = int((root / 'expires_at').read_text())
        while time.time() < exp:
            time.sleep(min(30, max(0.5, exp - time.time())))
        revoke(root)
    else:
        raise SystemExit('issue|revoke|expire')


if __name__ == '__main__':
    main()
