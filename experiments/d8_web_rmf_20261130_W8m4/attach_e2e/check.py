"""[점검] 호스트 웹 서버의 API로 중계·Agent 연결을 확인한다. 토큰은 파일에서 읽어 헤더에만 쓰고 출력하지 않는다."""
import json
import sys
import time
import urllib.request

base, token_file = sys.argv[1], sys.argv[2]
token = open(token_file).read().strip()
results = []


def api(path, body=None):
    req = urllib.request.Request(base + '/api/v1' + path, data=None if body is None else json.dumps(body).encode(),
                                 headers={'Authorization': 'Bearer ' + token, 'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=4) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b'{}')


def wait(name, fn, timeout=25):
    end, last = time.time() + timeout, None
    while time.time() < end:
        try:
            last = fn()
            if last:
                results.append((name, True)); print('PASS', name, str(last)[:160], flush=True); return last
        except Exception as e:                                   # noqa: BLE001
            last = type(e).__name__
        time.sleep(0.4)
    results.append((name, False)); print('FAIL', name, str(last)[:200], flush=True); return None


def robot():
    s, r = api('/robots/limo-01')
    return r if s == 200 else None


wait('server health', lambda: api('/health')[0] == 200)
wait('agent online through relay', lambda: (robot() or {}).get('online') and 'online')
wait('central/edge ONLINE, gate report', lambda: (lambda d: d.get('central') == 'ONLINE' and d.get('edge') == 'ONLINE'
     and d.get('goal_gate', {}).get('armed') is False and 'ONLINE')((robot() or {}).get('distributed') or {}))
wait('live map picture uploaded', lambda: (robot() or {}).get('map_meta', {}).get('bound_map_version') == 'live' and (robot() or {}).get('map_meta'))
lease = api('/robots/limo-01/lock', {'action': 'acquire', 'ttl_s': 120})[1]


def op(name):
    s, r = api('/robots/limo-01/distributed-op', {'op': name, 'lease_epoch': lease.get('epoch')})
    if s != 202:
        print('FAIL', name, s, r.get('error')); results.append((name + ' accepted', False)); return
    wait(name + ' delivered and confirmed', lambda: (lambda v: v[1].get('status') == 'SUCCEEDED' and v[1].get('detail'))(
        api('/robots/limo-01/distributed-op/' + r['command_id'])))


for name in ('arm', 'mapping_start', 'mapping_stop'):
    op(name)
s, stop = api('/robots/limo-01/stop-request', {'request_id': 'e2e-stop-1'})
if s == 202:
    wait('stop request confirmed (mock gate)', lambda: api('/robots/limo-01/stop-request/e2e-stop-1')[1].get('state') == 'STOP_CONFIRMED' and 'STOP_CONFIRMED', 20)
else:
    print('SKIP stop-request (server without r12)', s)
bad = [n for n, ok in results if not ok]
print('RESULT', 'PASS' if not bad else 'FAIL', len(results), 'checks', bad)
sys.exit(1 if bad else 0)
