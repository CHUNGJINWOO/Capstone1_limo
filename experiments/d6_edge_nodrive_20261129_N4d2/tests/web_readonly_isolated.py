"""[D6 2026-11-30 Claude-03] 읽기 전용 웹 관제 독립 시험(실제 fleet_server HTTP, 격리 netns 루프백, 실차·ROS 없음).

무엇을 보나(판정 기준, 미리 정함)
  R1 viewer 토큰으로 관제 읽기(GET /api/me·/dashboard·/robots·/events·robots/<id>/readiness·sensors)가 200이고, 가짜 Agent가 보낸 상태가 보인다.
  R2 viewer 토큰의 **모든 제어 POST**(임무·모드·맵핑·SLAM·지도 저장·기록·잠금·게이트 리셋·복구·수동·분산 운영·Central 지도·방문자 링크·안내)가 2xx가 아니다.
  R3 R2 전후로 서버 상태(명령 수·임무 수)가 바뀌지 않는다(거부가 부작용 없이 끝남).
  R4 토큰 없음·잘못된 토큰은 401.
서버는 V3e 실행 사본(C5r2)의 candidate/fleet_control을 그대로 쓴다(코드 수정 없음). 데이터·토큰은 격리 tmpfs에만 만든다(값 출력 안 함).
사용(격리): python3 -s -B web_readonly_isolated.py <fleet_control 경로> <기록 폴더>
"""
import json
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

FC, OUT = Path(sys.argv[1]).resolve(), Path(sys.argv[2])
if os.environ.get('D5_ISOLATED') != '1':
    sys.exit('격리 이름공간에서만')
OUT.mkdir(parents=True, exist_ok=False)
DATA, SEC, PORT, RID = '/tmp/d6web/data', '/tmp/d6web/secrets', 18999, 'limo-01'
env = dict(os.environ, PYTHONPATH=str(FC / 'server'), PYTHONDONTWRITEBYTECODE='1')
res, fails = [], []


def rec(name, ok, detail=''):
    detail = detail.decode(errors='replace') if isinstance(detail, bytes) else (str(detail) if not isinstance(detail, (int, str)) else detail)
    res.append({'name': name, 'ok': bool(ok), 'detail': detail}); (None if ok else fails.append(name))
    print(('PASS ' if ok else 'FAIL ') + name + ((' ' + str(detail)[:160]) if detail else ''), flush=True)


def call(method, path, tok=None, body=None):
    if path.startswith('/api/'):
        path = '/api/v1/' + path[len('/api/'):]          # [w2] 서버 API 접두사는 /api/v1(w1은 /api로 써서 전부 404 — 무효)
    req = urllib.request.Request('http://127.0.0.1:%d%s' % (PORT, path), method=method,
                                 data=None if body is None else json.dumps(body).encode(), headers={'Content-Type': 'application/json'})
    if tok:
        req.add_header('Authorization', 'Bearer ' + tok)
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


subprocess.run([sys.executable, '-s', '-B', '-m', 'fleet_server', 'init', '--data-dir', DATA, '--secrets-dir', SEC, '--robots', RID],
               env=env, check=True, capture_output=True)
tok = {n: open('%s/%s.token' % (SEC, n)).read().strip() for n in ('viewer', 'admin', 'agent-' + RID)}
log = open(OUT / 'server.log', 'w')
srv = subprocess.Popen([sys.executable, '-s', '-B', '-m', 'fleet_server', 'serve', '--data-dir', DATA, '--port', str(PORT), '--bind', '127.0.0.1'],
                       env=env, stdout=log, stderr=subprocess.STDOUT)
try:
    for _ in range(50):
        try:
            if call('GET', '/api/health')[0] in (200, 401):
                break
        except OSError:
            time.sleep(0.2)
    # 가짜 Agent: 등록 + 상태 1건(실제 로봇 아님)
    boot = 'testboot01'
    st, b = call('POST', '/api/agent/hello', tok['agent-' + RID], {'robot_id': RID, 'agent': {'boot_id': boot, 'version': 'w1'}})
    rec('agent_hello_registers_robot', st == 200, st)
    st, b = call('POST', '/api/agent/state', tok['agent-' + RID], {'robot_id': RID, 'seq': 1, 'agent_boot_id': boot, 'state': {'battery': {'percent': 77}, 'note': 'w1-fake'}})
    rec('agent_state_accepted', st == 200, (st, b[:120]))
    # R1
    for path in ('/api/me', '/api/dashboard', '/api/robots', '/api/events', '/api/robots/%s/readiness' % RID, '/api/robots/%s/sensors' % RID):
        st, b = call('GET', path, tok['viewer'])
        rec('R1_viewer_read %s' % path, st == 200, st)
    st, b = call('GET', '/api/robots', tok['viewer'])
    rec('R1_robot_visible_to_viewer', st == 200 and RID in b.decode(errors='replace'), st)
    # R3 기준 상태(관리자 읽기로 임무·명령 수)
    def counts():
        st, b = call('GET', '/api/dashboard', tok['admin']); d = json.loads(b)
        return len(d.get('missions') or []), sum(1 for e in (d.get('events') or []) if 'command' in json.dumps(e).lower())
    before = counts()
    # R2 제어 POST 전부(본문은 그럴듯한 값 — 거부는 본문 해석 전 권한에서 나야 한다)
    posts = ['/api/missions', '/api/robots/%s/mode' % RID, '/api/robots/%s/mapping' % RID, '/api/robots/%s/slam/start' % RID,
             '/api/robots/%s/slam/save' % RID, '/api/robots/%s/slam/stop' % RID, '/api/robots/%s/map-save' % RID,
             '/api/robots/%s/recording/start' % RID, '/api/robots/%s/lock' % RID, '/api/robots/%s/gate-reset' % RID,
             '/api/robots/%s/recover' % RID, '/api/robots/%s/manual-bench' % RID, '/api/robots/%s/distributed-op' % RID,
             '/api/robots/%s/central-map' % RID, '/api/robots/%s/navigation' % RID, '/api/robots/%s/services' % RID,
             '/api/visitor-links', '/api/guide/requests', '/api/guide/destinations', '/api/guide/service', '/api/map-registry/maps', '/api/map-registry/floors']
    body = {'robot_id': RID, 'mode': 'MAPPING', 'goal': {'x': 1.0, 'y': 0.0}, 'action': 'start', 'name': 'w1'}
    for path in posts:
        st, b = call('POST', path, tok['viewer'], body)
        # [w2] 거부 근거로 404는 인정하지 않는다(w1처럼 경로 오류도 404다). 401·403·405·409만 '권한·상태 거부'로 센다.
        rec('R2_viewer_post_refused %s' % path, st in (401, 403, 405, 409), (st, b[:80]))
    after = counts()
    rec('R3_no_side_effect(missions,command_events)', before == after, (before, after))
    # R4
    st, _ = call('GET', '/api/dashboard'); rec('R4_no_token_401', st == 401, st)
    st, _ = call('GET', '/api/dashboard', 'not-a-token'); rec('R4_bad_token_401', st == 401, st)
    # 정적 관제 화면이 내려오는지(브라우저 렌더링은 이 시험 밖)
    st, b = call('GET', '/'); rec('dashboard_html_served', st == 200 and b'<html' in b.lower()[:400], st)
finally:
    srv.terminate()
    try:
        srv.wait(10)
    except subprocess.TimeoutExpired:
        srv.kill()
    log.close()
(OUT / 'result.json').write_text(json.dumps({'checks': res, 'fails': fails}, indent=1, ensure_ascii=False))
print('RESULT %s fails=%d checks=%d' % ('WEB_READONLY_PASS' if not fails else 'WEB_READONLY_FAIL', len(fails), len(res)))
sys.exit(1 if fails else 0)
