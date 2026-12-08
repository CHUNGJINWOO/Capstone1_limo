"""웹 서버 API 호출 도우미(노트북). 기존 웹 API 를 그대로 호출하며 새 제어 경로가 아니다. 토큰은 파일에서 읽어 헤더에만 쓰고 출력하지 않는다.

학습 메모: 서버의 모드·위치 확정·안전 문맥·제어권(lease) 검사를 그대로 거친다. 아무것도 해제·우회하지 않는다.
"""
import json
import os
import urllib.error
import urllib.request
from pathlib import Path

DATA = Path(os.environ.get('D3DATA', Path.home() / '.local/share/capstone1_final/real/field1206n'))
BASE = 'http://127.0.0.1:%s/api/v1' % os.environ.get('PORT', '18530')


def api(path, body=None, role='operator', timeout=5):
    token = (DATA / 'secrets' / (role + '.token')).read_text().strip()
    req = urllib.request.Request(BASE + path, data=None if body is None else json.dumps(body).encode(),
                                 headers={'Authorization': 'Bearer ' + token, 'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read() or b'{}')
    except urllib.error.HTTPError as exc:
        try:
            return exc.code, json.loads(exc.read())
        except ValueError:
            return exc.code, {}
    except Exception as exc:                                   # 연결 실패는 값이 없는 상태이며 정상이 아니다
        return 0, {'error': type(exc).__name__}


def robot():
    code, j = api('/robots', role='viewer')
    return next((r for r in j.get('robots', []) if r.get('robot_id') == 'limo'), None) if code == 200 else None
