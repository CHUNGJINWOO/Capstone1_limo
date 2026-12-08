#!/usr/bin/env python3
"""방문자 전용 Gateway(2026-12-04). 공개(또는 사설망 시험)에는 관제 서버가 아니라 **이 프로세스만** 내보낸다.

구조: 휴대폰 → (Tailscale Serve/Funnel HTTPS) → 127.0.0.1:<gateway> → 127.0.0.1:<관제 서버>
- 허용 목록에 있는 방문자 화면 파일과 /api/v1/visitor/* 요청만 넘긴다. 그 밖은 전부 404(관제 서버에 닿지 않는다).
- API 는 `Authorization: Visitor <토큰>` 만 넘긴다. Bearer(운영자·Agent) 토큰은 여기서 거부한다.
- 원본 SLAM 영상(floorplans/.../slam/...)은 센서에서 나온 자료라 내보내지 않는다.
- 관제 서버에는 127.0.0.2 에서 접속한다. 인증 실패 잠금은 접속 IP 별이라, 외부 공격이 운영자(127.0.0.1) 로그인을 잠그지 못한다.
- 비밀(토큰)은 기록하지 않는다. 링크 토큰은 URL 조각(#t=)이라 서버에 전달되지도 않는다.

학습 메모: '허용 목록' 방식은 새 API 가 관제 서버에 생겨도 여기에 적기 전에는 밖에 보이지 않는다(차단 목록과 반대).
"""
import argparse
import http.client
import json
import re
import signal
import sys
import threading
import time
from collections import defaultdict, deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qsl, urlsplit

STATIC = {'/visitor.html', '/visitor.js', '/visitor.css', '/campus.js', '/campus.css', '/floorplan.js', '/floorplan-3d.js',
          '/vendor/three-display.js', '/vendor/three-LICENSE.txt'}
ID = r'[A-Za-z0-9_-][A-Za-z0-9_.-]{0,63}'          # 점으로 시작하는 이름(., ..)은 허용하지 않는다
API_GET = [re.compile(p) for p in (
    r'/api/v1/visitor/catalog', r'/api/v1/visitor/destinations', r'/api/v1/visitor/campus', r'/api/v1/visitor/campus/image\.png',
    r'/api/v1/visitor/floorplans/complex/model3d', rf'/api/v1/visitor/floorplans/building/{ID}/model3d',
    rf'/api/v1/visitor/floorplans/{ID}', rf'/api/v1/visitor/floorplans/{ID}/(display|model3d)', r'/api/v1/visitor/requests/gr_[a-f0-9]{12}')]
FLOOR_DISPLAY = re.compile(rf'(/api/v1/visitor/floorplans/{ID})/display')
FLOOR_META = re.compile(rf'/api/v1/visitor/floorplans/(?!complex/|building/){ID}')
API_POST = [re.compile(p) for p in (r'/api/v1/visitor/requests', r'/api/v1/visitor/requests/gr_[a-f0-9]{12}/cancel')]
VISITOR_AUTH = re.compile(r'Visitor [A-Za-z0-9_-]{16,64}')
SESSION = re.compile(r'[A-Za-z0-9_-]{16,64}')
MAX_BODY = 1024
MAX_RESPONSE = 12 * 1024 * 1024
CSP = "default-src 'self'; img-src 'self' blob: data:; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'; form-action 'self'"


class Limiter:
    """창(window) 안의 횟수 제한. 학습 메모: deque 에 시각을 넣고 오래된 것을 앞에서 버리면 '최근 N초' 횟수가 된다."""

    def __init__(self, limit, window):
        self.limit, self.window, self.q, self.lock = limit, window, defaultdict(deque), threading.Lock()

    def _trim(self, key, now):
        q = self.q[key]
        while q and now - q[0] > self.window:
            q.popleft()
        return q

    def full(self, key):
        with self.lock:
            return len(self._trim(key, time.monotonic())) >= self.limit

    def add(self, key):
        with self.lock:
            now = time.monotonic()
            self._trim(key, now).append(now)
            if len(self.q) > 4096:                      # 키를 바꿔 가며 보내도 메모리가 계속 늘지 않게
                for k in [k for k, v in self.q.items() if not v or now - v[-1] > self.window]:
                    del self.q[k]


def make_handler(backend_port, source, requests_per_min=240, auth_failures=5):
    traffic, failures = Limiter(requests_per_min, 60.0), Limiter(auth_failures, 600.0)
    slots = threading.BoundedSemaphore(24)

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.0'                   # 연결 재사용 없음: 남은 본문이 다음 요청에 섞이지 않는다
        timeout = 10
        server_version, sys_version = 'visitor-gateway', ''

        def log_message(self, fmt, *args):
            sys.stderr.write('gateway %s %s %s\n' % (self.client_key(), self.command, urlsplit(self.path).path[:120]))

        def client_key(self):
            # 앞단(tailscaled)이 붙이는 X-Forwarded-For 의 마지막 값. Gateway 는 루프백만 듣는다.
            fwd = (self.headers.get('X-Forwarded-For') or '') if getattr(self, 'headers', None) else ''
            return (fwd.split(',')[-1].strip() or self.client_address[0])[:64]

        def reply(self, status, body, ctype='application/json', cache='no-store'):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(status)
            for k, v in (('Content-Type', ctype), ('Content-Length', str(len(body))), ('Cache-Control', cache),
                         ('X-Content-Type-Options', 'nosniff'), ('X-Frame-Options', 'DENY'), ('Referrer-Policy', 'no-referrer'),
                         ('Content-Security-Policy', CSP)):
                self.send_header(k, v)
            self.end_headers()
            if self.command != 'HEAD':
                self.wfile.write(body)

        def fail(self, status, code, message):
            self.reply(status, {'error': {'code': code, 'message': message}})

        def do_GET(self):
            self.handle_any('GET')

        def do_HEAD(self):
            self.handle_any('GET')

        def do_POST(self):
            self.handle_any('POST')

        def handle_any(self, method):
            key = self.client_key()
            if traffic.full(key):
                return self.fail(429, 'rate_limited', 'too many requests')
            traffic.add(key)
            u = urlsplit(self.path)
            path = u.path
            # 퍼센트 인코딩·점 구간·겹친 슬래시는 해석 차이를 만들 수 있어 그대로 거부한다
            if not path.startswith('/') or '%' in path or '//' in path or '..' in path or '\\' in path or u.netloc:
                return self.fail(404, 'not_found', 'not found')
            if method == 'GET' and path == '/':
                path = '/visitor.html'
            if method == 'GET' and path in STATIC:
                return self.forward('GET', path, {})
            patterns = API_GET if method == 'GET' else API_POST
            if not any(p.fullmatch(path) for p in patterns):
                return self.fail(404, 'not_found', 'not found')
            auth, session = self.headers.get('Authorization', ''), self.headers.get('X-Visitor-Session', '')
            if failures.full(key):
                return self.fail(429, 'locked_out', 'too many failed attempts; try again later')
            if not VISITOR_AUTH.fullmatch(auth):
                failures.add(key)
                return self.fail(401, 'visitor_link_required', 'open the visitor link again (QR code)')
            headers = {'Authorization': auth}
            if session:
                if not SESSION.fullmatch(session):
                    return self.fail(400, 'bad_session', 'visitor session id required')
                headers['X-Visitor-Session'] = session
            query = ''
            if u.query:
                pairs = parse_qsl(u.query, keep_blank_values=True)
                if path != '/api/v1/visitor/destinations' or any(k not in ('floor_id', 'area_id', 'q') or len(v) > 64 for k, v in pairs):
                    return self.fail(404, 'not_found', 'not found')
                query = '?' + u.query
            body = None
            if method == 'POST':
                if self.headers.get('Transfer-Encoding'):
                    return self.fail(400, 'bad_request', 'Content-Length required')
                try:
                    n = int(self.headers.get('Content-Length') or 0)
                except ValueError:
                    return self.fail(400, 'bad_request', 'bad Content-Length')
                if not 0 <= n <= MAX_BODY:
                    return self.fail(413, 'too_large', 'body too large')
                body = self.rfile.read(n) if n else b'{}'
                headers['Content-Type'] = 'application/json'
            if method == 'GET' and (m := FLOOR_DISPLAY.fullmatch(path)):
                # '표시 지도'는 평면도가 없으면 원본 SLAM 영상으로 대체된다. 평면도일 때만 넘긴다.
                status, _, data = self.fetch('GET', m.group(1), headers)
                if status == 200 and json.loads(data).get('display') != 'floorplan':
                    status = 404
                if status != 200:
                    self.fail(status, 'unavailable', 'display map unavailable')
                else:
                    status = self.forward(method, path, headers)
            else:
                status = self.forward(method, path + query, headers, body)
            if status == 401:
                failures.add(key)

        def forward(self, method, target, headers, body=None):
            status, ctype, data = self.fetch(method, target, headers, body)
            if status >= 500:
                self.fail(503 if status == 503 else 502, 'unavailable', 'guide service unavailable')
                return status
            if target.endswith('.js'):
                ctype = 'text/javascript; charset=utf-8'
            if status == 200 and FLOOR_META.fullmatch(target):
                meta = json.loads(data)                          # 원본 SLAM 지도 목록·정합 정보는 내보내지 않는다
                meta.update(maps=[], alignment=None)
                if meta.get('display') != 'floorplan':
                    meta['display'] = None
                data = json.dumps(meta, ensure_ascii=False).encode()
            self.reply(status, data, ctype)
            return status

        def fetch(self, method, target, headers, body=None):
            """관제 서버에 한 번 요청한다. 연결 실패·과대 응답·서버 오류는 내용 없이 5xx 로만 알린다."""
            if not slots.acquire(timeout=5):
                return 503, '', b''
            try:
                conn = http.client.HTTPConnection('127.0.0.1', backend_port, timeout=10, source_address=(source, 0))
                try:
                    conn.request(method, target, body=body, headers=headers)
                    r = conn.getresponse()
                    data = r.read(MAX_RESPONSE + 1)
                finally:
                    conn.close()
            except (OSError, http.client.HTTPException):
                return 502, '', b''
            finally:
                slots.release()
            if len(data) > MAX_RESPONSE or r.status >= 500:
                return 502, '', b''
            return r.status, r.getheader('Content-Type') or 'application/octet-stream', data

    return Handler


def serve(port, backend_port, source='127.0.0.2', **limits):
    srv = ThreadingHTTPServer(('127.0.0.1', port), make_handler(backend_port, source, **limits))
    srv.daemon_threads = True
    return srv


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', type=int, required=True, help='loopback port of this gateway')
    ap.add_argument('--backend-port', type=int, required=True, help='loopback port of the fleet server')
    a = ap.parse_args()
    if a.port == a.backend_port:
        sys.exit('gateway and backend ports must differ')
    srv = serve(a.port, a.backend_port)
    stop = lambda *_: threading.Thread(target=srv.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    print(f'visitor gateway http://127.0.0.1:{srv.server_port}/ -> backend 127.0.0.1:{a.backend_port}', flush=True)
    srv.serve_forever()
    srv.server_close()
    print('gateway stopped', flush=True)


if __name__ == '__main__':
    main()
