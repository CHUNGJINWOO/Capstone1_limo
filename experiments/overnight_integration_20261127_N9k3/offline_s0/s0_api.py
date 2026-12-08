"""S0 시험용 Fleet HTTP 클라이언트(운영 웹이 쓰는 API 와 같은 경로). 토큰은 해당 run 의 secrets 만 읽는다."""
import json, time, uuid, urllib.request, urllib.error
from pathlib import Path


class Fleet:
    def __init__(self, run, port=28490, robot='pcu_sim'):
        self.run, self.base, self.rid = Path(run), f'http://127.0.0.1:{port}/api/v1', robot
        self.tok = {n: (self.run / f'secrets/{n}.token').read_text().strip() for n in ('admin', 'operator', 'viewer')}

    def req(self, method, path, body=None, role='operator', token=None, raw=False, timeout=5):
        r = urllib.request.Request(self.base + path, method=method, data=None if body is None else json.dumps(body).encode(),
                                   headers={'Authorization': 'Bearer ' + (token or self.tok[role]), 'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(r, timeout=timeout) as x:
                data = x.read()
                return x.status, (data if raw else json.loads(data or b'null'))
        except urllib.error.HTTPError as e:
            data = e.read()
            try:
                return e.code, json.loads(data)
            except Exception:
                return e.code, data[:300]
        except Exception as e:
            return None, str(e)

    def get(self, path, **kw):
        return self.req('GET', path, **kw)[1]

    def robot(self):
        return self.get(f'/robots/{self.rid}')

    def mode(self):
        return self.get(f'/robots/{self.rid}/mode')

    def mapping(self):
        return self.get(f'/robots/{self.rid}/mapping')

    def lease(self, action='acquire', **kw):
        return self.req('POST', f'/robots/{self.rid}/lock', {'action': action, 'ttl_s': 60}, **kw)

    def set_mode(self, target, epoch, **kw):
        return self.req('POST', f'/robots/{self.rid}/mode', {'target': target, 'idempotency_key': uuid.uuid4().hex, 'epoch': epoch}, **kw)

    def wait(self, fn, t=30, step=0.5):
        end = time.time() + t; last = None
        while time.time() < end:
            try:
                last = fn()
                if last:
                    return last
            except Exception as e:
                last = repr(e)
            time.sleep(step)
        return None
