#!/usr/bin/env python3
"""방문객 안내 API 의 HTTP 수준 모의 시험(ROS·로봇 없음, 127.0.0.1 임시 포트).

역할: 실제 http_api 처리기와 서버 로직 위에서 ① 권한 분리(방문객 토큰은 운영 API 불가, 그 반대도) ② 중복 요청 ③ 동시 요청
  ④ 링크별 rate limit ⑤ 타 세션 접근 차단 ⑥ 폐기·만료 ⑦ 방문객이 좌표·모터 명령을 주입할 수 없음 ⑧ 대기열 폭주를 확인한다.
필요성: 기존 단위 시험은 함수 호출 중심이라 동시 HTTP 요청과 인증 실패 잠금의 영향을 보지 않는다.
데이터 흐름: 시험 → HTTP → Fleet(:memory: DB, 합성 VERIFIED 지도, 가짜 로봇 'R'). 로봇 전달(dispatch_next)은 비활성.
한계: 안전 문맥(safety_context)은 모의로 통과시킨다. 실제 주행·안전 승인은 검증하지 않는다.
사용: test_visitor_http.py <fleet_control 사본 경로>"""
import collections, json, re, sys, threading, time, urllib.error, urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

FC = Path(sys.argv[1]).resolve(); sys.path[:0] = [str(FC / 'server'), str(FC / 'tests')]
import test_phase5_guide as G  # noqa: E402  (합성 지도·가짜 로봇 구성 재사용)
from fleet_server.auth import Auth, init_tokens  # noqa: E402
from fleet_server import http_api  # noqa: E402
from fleet_server.http_api import make_handler  # noqa: E402
from http.server import ThreadingHTTPServer  # noqa: E402

R = []; NOTES = {}


def check(n, ok, d=None):
    R.append(bool(ok)); print(('PASS ' if ok else 'FAIL ') + n + ('' if ok else f' :: {str(d)[:300]}'))


class H:
    def __init__(self):
        self.g = G.Guide('test_availability_reasons'); self.g.setUp(); f = self.g.f
        init_tokens(f'{self.g.tmp}/data', f'{self.g.tmp}/secrets', ['R'])
        self.auth = Auth(f'{self.g.tmp}/data')
        self.tok = {n: Path(f'{self.g.tmp}/secrets/{n}.token').read_text().strip() for n in ('admin', 'operator', 'viewer', 'agent-R')}
        self.dest = self.g.dest()
        f.set_guide_service(G.OPER, {'robot_id': 'R', 'enabled': True})
        self.srv = getattr(http_api, '_HTTPServer', ThreadingHTTPServer)(('127.0.0.1', 0), make_handler(f, self.auth, map_registry=self.g.reg)); self.srv.daemon_threads = True
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        self.base = f'http://127.0.0.1:{self.srv.server_address[1]}/api/v1'

    def req(self, method, path, body=None, auth=None, session=None):
        h = {'Content-Type': 'application/json'}
        if auth: h['Authorization'] = auth
        if session: h['X-Visitor-Session'] = session
        r = urllib.request.Request(self.base + path, method=method, data=None if body is None else json.dumps(body).encode(), headers=h)
        for attempt in range(5):
            try:
                with urllib.request.urlopen(r, timeout=10) as x:
                    return x.status, json.loads(x.read() or b'null')
            except urllib.error.HTTPError as e:
                return e.code, json.loads(e.read() or b'null')
            except (ConnectionResetError, urllib.error.URLError):      # 동시 접속이 listen backlog 를 넘으면 연결이 거절된다
                NOTES['connection_resets'] = NOTES.get('connection_resets', 0) + 1
                time.sleep(0.2)
        return None, None

    def link(self, ttl=3600):
        return self.req('POST', '/visitor-links', {'label': 'qr', 'ttl_s': ttl}, auth='Bearer ' + self.tok['admin'])[1]

    def close(self):
        self.srv.shutdown(); self.g.tearDown()


def code(res):
    return ((res or {}).get('error') or {}).get('code') if isinstance(res, dict) else None


h = H(); L = h.link(); V = 'Visitor ' + L['token']; s1 = 'a' * 20
for role in ('operator', 'viewer'):
    st, res = h.req('POST', '/visitor-links', {'label': 'x', 'ttl_s': 3600}, auth='Bearer ' + h.tok[role]); check(f'01 {role} 는 방문객 링크 발급 불가', st == 403, (st, res))
routes = [('GET', '/robots'), ('GET', '/robots/R'), ('POST', '/robots/R/lock'), ('POST', '/robots/R/mode'), ('POST', '/robots/R/mapping'), ('POST', '/robots/R/manual-bench'),
          ('POST', '/robots/R/missions'), ('GET', '/events'), ('GET', '/dashboard'), ('POST', '/guide/destinations'), ('POST', '/guide/service'), ('POST', '/robots/R/gate-reset'),
          ('GET', '/map-registry/maps'), ('POST', '/agent/hello')]
got = {}
for m, p in routes:
    h.auth.fail.clear()
    st, res = h.req(m, p, {} if m == 'POST' else None, auth=V, session=s1); got[p] = st
check('02 방문객 토큰은 운영 API 전부 거부(401/403/404)', all(v in (401, 403, 404) for v in got.values()), got)
h.auth.fail.clear()
st, res = h.req('GET', '/visitor/catalog', auth='Bearer ' + h.tok['admin'], session=s1); check('03 운영 Bearer 토큰은 방문객 API 에서 거부', st == 401, (st, res))
st, res = h.req('GET', '/visitor/catalog'); check('04 토큰 없음 거부', st == 401, st)
st, res = h.req('GET', '/visitor/catalog', auth=V, session='short'); check('05 세션 형식 검사', st == 400, st)
h.auth.fail.clear()
st, res = h.req('GET', '/visitor/destinations', auth=V, session=s1)
d0 = res['destinations'][0] if st == 200 and res['destinations'] else {}
check('06 방문객 목적지 목록: 좌표·로봇·지도 내부정보 없음', st == 200 and d0 and not ({'x', 'y', 'yaw', 'robot_id', 'content_sha256'} & set(d0)), d0)
check('07 목적지 이용 가능 표시', d0.get('available') is True, d0)

# 08 같은 세션의 동시 요청 20개 → 하나만 생성
with ThreadPoolExecutor(20) as ex:
    out = list(ex.map(lambda _: h.req('POST', '/visitor/requests', {'destination_id': h.dest['destination_id']}, auth=V, session=s1), range(20)))
c = collections.Counter((st, code(res)) for st, res in out); NOTES['same_session'] = {str(k): v for k, v in c.items()}
n_missions = h.g.db.one('SELECT COUNT(*) n FROM missions')['n']
check('08 같은 세션 동시 20요청 → 1건만 생성·임무 1건', c[(201, None)] == 1 and c[(409, 'request_active')] == 19 and n_missions == 1, (c, n_missions))
rq = next(res for st, res in out if st == 201)
# 09 다른 세션은 조회·취소 불가
st, res = h.req('GET', f"/visitor/requests/{rq['request_id']}", auth=V, session='b' * 20); check('09 타 세션 조회 불가', st == 404, (st, res))
st, res = h.req('POST', f"/visitor/requests/{rq['request_id']}/cancel", {}, auth=V, session='b' * 20); check('10 타 세션 취소 불가', st == 404, (st, res))
L2 = h.link()
st, res = h.req('GET', f"/visitor/requests/{rq['request_id']}", auth='Visitor ' + L2['token'], session=s1); check('11 타 링크 조회 불가', st == 404, (st, res))
# 12 좌표·모터 필드 주입 무시
st, res = h.req('POST', '/visitor/requests', {'destination_id': h.dest['destination_id'], 'x': 99, 'y': 99, 'linear': 1.0, 'robot_id': 'R2'}, auth=V, session='c' * 20)
m = h.g.db.q('SELECT * FROM missions'); goals = [json.loads(x.get('goal_json') or x.get('params_json') or '{}') for x in m] if m else []
check('12 주입 좌표 무시: 임무는 등록 목적지만', st == 201 and len(m) == 1 and res['status'] == 'QUEUED' and not any(re.search(r'"(x|y)":\s*99', str(v)) for row in m for v in dict(row).values()), (st, res, len(m)))
st, res = h.req('POST', '/visitor/requests', {'destination_id': 'nope'}, auth=V, session='d' * 20); check('13 없는 목적지 거부', st == 404, (st, res))
# 14 여러 세션 동시 → 로봇 임무 1건, 링크 rate limit
with ThreadPoolExecutor(30) as ex:
    out = list(ex.map(lambda i: h.req('POST', '/visitor/requests', {'destination_id': h.dest['destination_id']}, auth=V, session=f'sess{i:03d}' + 'z' * 16), range(30)))
c = collections.Counter((st, code(res)) for st, res in out); NOTES['many_sessions'] = {str(k): v for k, v in c.items()}
total = h.g.db.one('SELECT COUNT(*) n FROM guide_requests WHERE link_id=?', (L['link_id'],))['n']
active_m = h.g.db.one("SELECT COUNT(*) n FROM missions WHERE status IN ('QUEUED','DISPATCHED','ACCEPTED','EXECUTING','CANCELING')")['n']
check('14 동시 다세션에도 로봇의 활성 임무는 1건', active_m == 1, active_m)
check('15 링크별 생성 한도(분당 10 이하) 준수·초과는 429', total <= 10 and (c[(429, 'rate_limited')] + c[(429, 'queue_full')]) > 0, (total, c))
st, res = h.req('POST', f"/visitor/requests/{rq['request_id']}/cancel", {}, auth=V, session=s1); check('16 본인 취소 접수', st == 202 and res['status'] in ('CANCELING', 'CANCELED'), (st, res))
st2, res2 = h.req('POST', f"/visitor/requests/{rq['request_id']}/cancel", {}, auth=V, session=s1); check('17 중복 취소는 상태를 되돌리지 않음', st2 == 202 and res2['status'] in ('CANCELING', 'CANCELED'), (st2, res2))
h.req('POST', f"/visitor-links/{L['link_id']}/revoke", {}, auth='Bearer ' + h.tok['admin'])
h.auth.fail.clear()
st, res = h.req('GET', '/visitor/catalog', auth=V, session=s1); check('18 폐기 링크 거부', st == 401, st)
h.g.db.x('UPDATE visitor_links SET expires_at=? WHERE link_id=?', (time.time() - 1, L2['link_id']))
st, res = h.req('GET', '/visitor/catalog', auth='Visitor ' + L2['token'], session=s1); check('19 만료 링크 거부', st == 401, st)
# 20 서비스 중지·lease 변경 시 새 요청 불가
h.auth.fail.clear(); L3 = h.link(); V3 = 'Visitor ' + L3['token']
h.g.f.lease_action('R', G.OPER, 'release')
st, res = h.req('POST', '/visitor/requests', {'destination_id': h.dest['destination_id']}, auth=V3, session='e' * 20)
check('20 운영자 lease 해제 후 요청은 임무를 만들지 않음', st == 201 and res['status'] in ('UNAVAILABLE', 'QUEUED') and h.g.db.one("SELECT COUNT(*) n FROM missions")['n'] == 1, (st, res))
# 21 관찰: 세션을 바꿔 가며 분당 한도로 대기열을 계속 늘릴 수 있는지(대기열 상한)
q = h.g.db.one("SELECT COUNT(*) n FROM guide_requests WHERE link_id=? AND status IN ('RECEIVED','QUEUED','ACCEPTED','IN_PROGRESS','CANCELING')", (L['link_id'],))['n']
NOTES['active_requests_on_one_link'] = q
check('21 한 링크의 진행·대기 요청 상한 5(보강)', q <= 5, q)
# 22 관찰: 잘못된 토큰 10회 뒤 같은 IP 의 정상 방문객·운영자 영향
h.auth.fail.clear()
for i in range(10):
    h.req('GET', '/visitor/catalog', auth='Visitor ' + 'x' * 30, session=s1)
sbad, rbad = h.req('GET', '/visitor/catalog', auth='Visitor ' + 'x' * 30, session=s1)
sv, rv = h.req('GET', '/visitor/catalog', auth=V3, session=s1); so, ro = h.req('GET', '/guide/destinations', auth='Bearer ' + h.tok['operator'])
NOTES['after_10_bad_visitor_tokens_same_ip'] = {'bad_visitor': [sbad, code(rbad)], 'valid_visitor': [sv, code(rv)], 'operator': [so, code(ro)]}
check('22 잘못된 방문객 토큰 반복 → 이후 잘못된 시도는 429', sbad == 429, (sbad, rbad))
check('23 그래도 정상 방문객·운영자는 차단되지 않음(보강)', sv == 200 and so == 200, NOTES['after_10_bad_visitor_tokens_same_ip'])
h.auth.fail.clear()
for i in range(10):
    h.req('GET', '/guide/destinations', auth='Bearer ' + 'y' * 40)
so, ro = h.req('GET', '/guide/destinations', auth='Bearer ' + h.tok['operator']); check('24 운영 인증 실패 잠금은 기존대로 동작', so == 429, (so, ro))
h.close()
print('NOTES', json.dumps(NOTES, ensure_ascii=False))
print(f'{sum(R)}/{len(R)} PASS'); sys.exit(0 if all(R) else 1)
