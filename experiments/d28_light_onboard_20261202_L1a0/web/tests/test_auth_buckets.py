#!/usr/bin/env python3
"""[Claude-04 D28 v3] 실제 서버 프로세스에 대한 실패 한도 분리 확인(ROS 없음, 격리 netns에서 실행). 토큰 값은 출력하지 않는다.
사용: test_auth_buckets.py <fleet_control 사본> <빈 작업 폴더>"""
import json, os, subprocess, sys, time, urllib.error, urllib.request
from pathlib import Path

code, T = Path(sys.argv[1]).resolve(), Path(sys.argv[2])
env = dict(os.environ, PYTHONPATH=str(code / 'server'), PYTHONDONTWRITEBYTECODE='1')
subprocess.run([sys.executable, '-s', '-m', 'fleet_server', 'init', '--data-dir', str(T / 'data'), '--secrets-dir', str(T / 'sec'), '--robots', 'limo'], env=env, check=True, capture_output=True)
tok = {n: (T / 'sec' / (n + '.token')).read_text().strip() for n in ('admin', 'operator', 'viewer', 'agent-limo')}
BASE = 'http://127.0.0.1:18522/api/v1'
res, server = [], [None]


def check(name, ok, detail=''):
    res.append(ok); print('[%s] %s %s' % ('PASS' if ok else 'FAIL', name, str(detail)[:160]))


def fresh():
    if server[0]:
        server[0].terminate(); server[0].wait(10)
    server[0] = subprocess.Popen([sys.executable, '-s', '-m', 'fleet_server', 'serve', '--data-dir', str(T / 'data'), '--port', '18522', '--onboard-locked-mapping'],
                                 env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for _ in range(60):
        try:
            urllib.request.urlopen(BASE + '/health', timeout=1); return
        except Exception:
            time.sleep(0.1)
    raise RuntimeError('server did not start')


def call(path, token, body=None):
    h = {'Content-Type': 'application/json'}
    if token is not None: h['Authorization'] = 'Bearer ' + token
    req = urllib.request.Request(BASE + path, data=None if body is None else json.dumps(body).encode(), headers=h, method='POST' if body is not None else 'GET')
    try:
        with urllib.request.urlopen(req, timeout=5) as r: return r.status, r.read()
    except urllib.error.HTTPError as e: return e.code, e.read()


user = lambda t: call('/me', t)[0]
agent = lambda t: call('/agent/hello', t, {'robot_id': 'limo', 'agent': {'boot_id': 'b' * 12, 'mode': 'mock', 'simulated': True}})[0]
try:
    fresh()
    check('baseline', user(tok['operator']) == 200 and agent(tok['agent-limo']) == 200)
    codes = [user('wrong-%d' % i) for i in range(12)]
    check('user_threshold_kept_10', codes == [401] * 10 + [429] * 2, codes)
    check('user_locked_even_with_valid_token', user(tok['operator']) == 429 and user(tok['viewer']) == 429)
    check('agent_not_blocked_by_user_failures', agent(tok['agent-limo']) == 200, agent(tok['agent-limo']))
    fresh()
    codes = [agent('wrong-%d' % i) for i in range(12)]
    check('agent_threshold_kept_10', codes == [401] * 10 + [429] * 2, codes)
    check('agent_locked_even_with_valid_token', agent(tok['agent-limo']) == 429)
    check('user_not_blocked_by_agent_failures', user(tok['operator']) == 200)
    fresh()
    wrong = call('/agent/hello', 'wrong', {'robot_id': 'limo'})
    for n in ('operator', 'admin', 'viewer'):
        got = call('/agent/hello', tok[n], {'robot_id': 'limo'})
        check('valid_%s_token_on_agent_path_indistinguishable' % n, got == wrong and got[0] == 401, got[0])
    codes = [agent(tok['operator']) for _ in range(8)]                 # 위 4회 + 6회 = 10회에서 잠김
    check('user_tokens_on_agent_path_are_counted', codes[:6] == [401] * 6 and codes[6:] == [429] * 2, codes)
    check('user_path_unaffected_by_that', user(tok['operator']) == 200)
    fresh()
    for i in range(10): user('wrong-%d' % i)
    check('locked_user_cannot_probe_via_agent_path', call('/agent/hello', tok['operator'], {'robot_id': 'limo'}) == wrong)
    fresh()
    check('agent_token_on_user_path_still_403', call('/robots/limo/lock', tok['agent-limo'], {'action': 'acquire'})[0] == 403)
    check('operator_cannot_act_as_agent', agent(tok['operator']) == 401)
    for _ in range(20): user(None); agent(None)
    check('missing_token_401_not_counted', user(None) == 401 and agent(None) == 401 and user(tok['operator']) == 200 and agent(tok['agent-limo']) == 200)
    fresh()
    codes = [call('/visitor/catalog', 'bad-%d' % i)[0] for i in range(12)]
    check('visitor_failures_stay_in_user_bucket', agent(tok['agent-limo']) == 200, (codes, user(tok['operator'])))
    fresh()
    a = json.loads((T / 'data/auth.json').read_text())
    a['tokens'] = [e for e in a['tokens'] if e['role'] != 'agent']
    (T / 'data/auth.json.new').write_text(json.dumps(a)); os.replace(T / 'data/auth.json.new', T / 'data/auth.json')
    codes = [agent(tok['agent-limo']) for _ in range(11)]
    check('revoked_agent_rejected_then_locked', codes[:10] == [401] * 10 and codes[10] == 429, codes)
    check('revoked_agent_does_not_block_users', user(tok['operator']) == 200)
finally:
    if server[0]:
        server[0].terminate(); server[0].wait(10)
    print('SUMMARY pass=%d fail=%d' % (sum(res), len(res) - sum(res)))
    sys.exit(0 if res and all(res) else 1)
