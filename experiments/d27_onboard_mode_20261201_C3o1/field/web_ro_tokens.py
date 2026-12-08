#!/usr/bin/env python3
"""[읽기 전용 웹] 최소 권한 토큰 발급·만료·폐기. 값은 어디에도 출력하지 않는다.

사용: web_ro_tokens.py issue  <새 폴더> <robot_id> <유효시간(분)>
      web_ro_tokens.py revoke <폴더>               # 모든 토큰 즉시 폐기(auth.json을 빈 목록으로)
      web_ro_tokens.py expire <폴더>               # 만료 시각까지 기다렸다가 revoke
학습 메모: 기존 fleet_server/auth.py 형식(sha256만 저장, 0600)을 그대로 쓴다. 서버에는 만료 기능이 없어 이 도구가 만료 시각에
auth.json을 바꾼다(서버는 파일 서명이 바뀌면 다시 읽는다). admin·operator 항목은 만들지 않는다 → 조회(viewer)와 로봇 보고(agent)만 가능.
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
        for name, role, rid in (('viewer', 'viewer', None), (f'agent-{robot}', 'agent', robot)):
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
