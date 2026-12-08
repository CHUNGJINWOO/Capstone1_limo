#!/usr/bin/env python3
"""[온보드 맵핑 웹] 최소 권한 토큰 발급·만료·폐기(web_ro_tokens.py의 방식, operator 추가). 값은 어디에도 출력하지 않는다.

사용: web_mapping_tokens.py issue  <새 폴더> <robot_id> <유효시간(분)> [--with-admin]
      web_mapping_tokens.py add-admin <폴더>            # 기존 폴더에 admin 추가(사용자 승인 뒤)
      web_mapping_tokens.py revoke <폴더>               # 모든 토큰 즉시 폐기(auth.json을 빈 목록으로)
      web_mapping_tokens.py expire <폴더>               # 만료 시각까지 기다렸다가 revoke
만드는 것: viewer(조회), operator(Lease·맵핑 명령·지도 등록·비상정지 요청), agent-<robot>(로봇 보고). admin은 기본으로 만들지 않는다. [2026-12-04] --with-admin 은 방문자 QR 링크 발급·폐기에 필요한 admin 을 같은 만료 시간으로 더한다.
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
        extra = sys.argv[5:]
        assert extra in ([], ['--with-admin']), '추가 인자는 --with-admin 만'
        os.umask(0o077)
        root.mkdir(parents=True, exist_ok=False)
        (root / 'data').mkdir()
        (root / 'secrets').mkdir()
        entries = []
        roles = [('viewer', 'viewer', None), ('operator', 'operator', None), (f'agent-{robot}', 'agent', robot)]
        if extra:
            roles.append(('admin', 'admin', None))          # 학습 메모: 파일은 노트북에만 둔다(LIMO 로는 agent 토큰만 보낸다)
        for name, role, rid in roles:
            tok = secrets.token_urlsafe(32)
            entries.append({'name': name, 'role': role, 'robot_id': rid, 'sha256': hashlib.sha256(tok.encode()).hexdigest()})
            write_private(root / f'secrets/{name}.token', tok + '\n')
        exp = time.time() + minutes * 60
        write_private(root / 'data/auth.json', json.dumps({'tokens': entries}, indent=1))
        write_private(root / 'expires_at', str(int(exp)) + '\n')
        print('issued roles:', [e['role'] for e in entries], 'expires', time.strftime('%F %T', time.localtime(exp)), 'dir', root)
    elif cmd == 'add-admin':
        # [2026-12-04] 맵핑 때 만든 폴더에 admin 하나를 더한다. 만료·폐기는 같은 auth.json 이라 함께 적용된다.
        os.umask(0o077)
        doc = json.loads((root / 'data/auth.json').read_text())
        entries = doc.get('tokens') or []
        assert entries, '폐기·만료된 폴더에는 더하지 않는다(새로 issue)'
        assert time.time() < int((root / 'expires_at').read_text()), '만료된 폴더'
        assert not any(e.get('role') == 'admin' for e in entries) and not (root / 'secrets/admin.token').exists(), 'admin 이 이미 있다'
        tok = secrets.token_urlsafe(32)
        write_private(root / 'secrets/admin.token', tok + '\n')
        entries.append({'name': 'admin', 'role': 'admin', 'robot_id': None, 'sha256': hashlib.sha256(tok.encode()).hexdigest()})
        write_private(root / 'data/auth.json', json.dumps({'tokens': entries}, indent=1))
        print('added role: admin, expires', time.strftime('%F %T', time.localtime(int((root / 'expires_at').read_text()))))
    elif cmd == 'revoke':
        revoke(root)
    elif cmd == 'expire':
        exp = int((root / 'expires_at').read_text())
        while time.time() < exp:
            time.sleep(min(30, max(0.5, exp - time.time())))
        revoke(root)
    else:
        raise SystemExit('issue|add-admin|revoke|expire')


if __name__ == '__main__':
    main()
