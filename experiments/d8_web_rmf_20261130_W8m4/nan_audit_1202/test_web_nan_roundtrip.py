"""[Claude-04] 웹 왕복: Agent 상태에 NaN이 들어오면 서버 응답이 브라우저의 JSON.parse로 읽히는가. 실제 라우터·DB, 소켓 없음."""
import json
import math
import subprocess
import unittest

import test_phase5_guide as baseline
import test_d4_integration as d4


class NaNRoundTrip(d4.Http):
    def body(self):
        status, payload = self.request('GET', '/api/v1/robots', 'admin')
        self.assertEqual(status, 200)
        return payload if isinstance(payload, (bytes, str)) else json.dumps(payload)

    def browser_parses(self, text):
        p = subprocess.run(['node', '-e', 'JSON.parse(require("fs").readFileSync(0,"utf8"))'], input=text if isinstance(text, str) else text.decode(),
                           capture_output=True, text=True, timeout=20)
        return p.returncode == 0

    def test_W1_nan_in_agent_state_breaks_browser_parsing(self):
        r = self.f.robots['R']
        for key in ('first_seen', 'last_seen', 'map_version', 'map_meta'):
            r.setdefault(key, None)                       # 시험 fixture에 없는 등록 정보
        r.setdefault('agent', {})
        before = self.browser_parses(self.body())
        # Agent HTTP 본문을 서버가 읽는 방식과 같게: json.loads는 NaN 리터럴을 받는다.
        state = json.loads('{"battery": {"voltage_v": NaN}, "mode": "mock"}')
        self.assertTrue(math.isnan(state['battery']['voltage_v']))
        r.update(state=state)
        text = self.body()
        after = self.browser_parses(text)
        print('[W1] browser can parse /robots before=%s after_nan_state=%s contains_NaN_literal=%s' % (before, after, 'NaN' in str(text)))
        self.assertTrue(before)
        self.assertFalse(after)


del d4.Http.test_operator_cannot_write_map_motion_or_admin_api
for _name in [n for n in dir(d4.Http) if n.startswith('test_')]:
    delattr(d4.Http, _name)
del baseline
if __name__ == '__main__':
    unittest.main(verbosity=2)
