"""[D8 T1] 시험 전용: 제어 요청의 성공 경로를 admin 계정으로 바꾸고, 일반 운영자가 여전히 403인지 단언을 더한다.
제품 코드·권한은 바꾸지 않는다. 사용: t1_test_accounts.py <트리의 candidate/fleet_control>"""
import re
import sys
from pathlib import Path

T = Path(sys.argv[1]) / 'tests'


def sub(name, old, new, count=1):
    p = T / name
    text = p.read_text()
    assert text.count(old) == count, (name, text.count(old), old[:80])
    p.write_text(text.replace(old, new))


f = 'test_r3_r4_http.py'
sub(f, "self.viewer=(p/'sec/viewer.token').read_text().strip()",
    "self.viewer=(p/'sec/viewer.token').read_text().strip();self.admin=(p/'sec/admin.token').read_text().strip()")
sub(f, "  status,lease=self.req('POST','/robots/r/lock',self.op,{'action':'acquire'});self.assertEqual(status,200)\n",
    "  self.assertEqual(self.req('POST','/robots/r/lock',self.op,{'action':'acquire'})[0],403)   # 제어는 admin만\n"
    "  status,lease=self.req('POST','/robots/r/lock',self.admin,{'action':'acquire'});self.assertEqual(status,200)\n")
sub(f, "  self.assertEqual(self.req('POST','/missions',self.viewer,body)[0],403)\n",
    "  self.assertEqual(self.req('POST','/missions',self.viewer,body)[0],403)\n"
    "  self.assertEqual(self.req('POST','/missions',self.op,body)[0],403)\n")
text = (T / f).read_text()
head, tail = text.split("  self.assertEqual(self.req('POST','/missions',self.op,body)[0],403)\n")
(T / f).write_text(head + "  self.assertEqual(self.req('POST','/missions',self.op,body)[0],403)\n" + tail.replace("'/missions',self.op,", "'/missions',self.admin,"))

f = 'test_safety_context_v1_http.py'
sub(f, "  status,lease=self.req('POST','/robots/r/lock',self.op,{'action':'acquire'});self.assertEqual(status,200)\n",
    "  self.assertEqual(self.req('POST','/robots/r/lock',self.op,{'action':'acquire'})[0],403)\n"
    "  status,lease=self.req('POST','/robots/r/lock',self.admin,{'action':'acquire'});self.assertEqual(status,200)\n")
sub(f, "  self.assertEqual(self.req('POST','/missions',self.op,body)[0],201)\n",
    "  self.assertEqual(self.req('POST','/missions',self.op,body)[0],403)\n"
    "  self.assertEqual(self.req('POST','/missions',self.admin,body)[0],201)\n")
sub(f, "  self.assertEqual(self.req('POST','/missions',self.op,body)[0],200)\n",
    "  self.assertEqual(self.req('POST','/missions',self.admin,body)[0],200)\n")

f = 'test_server_agent_safety_e2e.py'
sub(f, "  code,self.lease=self.req('POST','/robots/r/lock',self.op,{'action':'acquire'});self.assertEqual(code,200)\n",
    "  self.assertEqual(self.req('POST','/robots/r/lock',self.op,{'action':'acquire'})[0],403)\n"
    "  code,self.lease=self.req('POST','/robots/r/lock',self.admin,{'action':'acquire'});self.assertEqual(code,200)\n")
p = T / f
text = p.read_text()
first = text.index("403)\n") + len("403)\n")
p.write_text(text[:first] + text[first:].replace("self.op,", "self.admin,"))

f = 'test_static_dashboard.py'
sub(f, "        code, lease = self.api('POST', '/robots/ROBOT_USER/lock', self.op, {'action': 'acquire', 'ttl_s': 30, 'note': 'ui test'})\n",
    "        self.assertEqual(self.api('POST', '/robots/ROBOT_USER/lock', self.op, {'action': 'acquire'})[0], 403)   # 제어는 admin만\n"
    "        code, lease = self.api('POST', '/robots/ROBOT_USER/lock', self.admin, {'action': 'acquire', 'ttl_s': 30, 'note': 'ui test'})\n")
sub(f, "        code, m = self.api('POST', '/missions', self.op, {\n", "        code, m = self.api('POST', '/missions', self.admin, {\n")
sub(f, "        self.assertEqual(self.api('POST', f\"/missions/{m['mission_id']}/cancel\", self.op, {})[0], 202)\n"
       "        self.assertEqual(self.api('POST', '/robots/ROBOT_USER/lock', self.op, {'action': 'release'})[0], 200)\n",
    "        self.assertEqual(self.api('POST', f\"/missions/{m['mission_id']}/cancel\", self.op, {})[0], 403)\n"
    "        self.assertEqual(self.api('POST', f\"/missions/{m['mission_id']}/cancel\", self.admin, {})[0], 202)\n"
    "        self.assertEqual(self.api('POST', '/robots/ROBOT_USER/lock', self.admin, {'action': 'release'})[0], 200)\n")

f = 'test_map_registry_http_upload.py'
sub(f, "        return self.req('POST', '/api/v1/map-registry/maps', token or self.op, body,", "        return self.req('POST', '/api/v1/map-registry/maps', token or self.admin, body,")
sub(f, "        for who in (self.viewer, self.agent):\n", "        for who in (self.viewer, self.agent, self.op):               # 일반 운영자도 등록 불가\n")
sub(f, "        # operator and admin may register\n        self.assertEqual(self.upload('op_ok', token=self.op)[0], 201)\n",
    "        # only an admin may register\n        self.assertEqual(self.upload('op_no', token=self.op)[0], 403)\n")
sub(f, "        self.assertEqual(regs[0]['actor'], 'operator')\n", "        self.assertEqual(regs[0]['actor'], 'admin')\n")
sub(f, "[('NONE', 'UNVERIFIED', 'operator')])", "[('NONE', 'UNVERIFIED', 'admin')])")
p = T / f
text = p.read_text()
i = text.index('    def test_hierarchy_routes_idempotent(self):')
p.write_text(text[:i] + re.sub(r"(self\.req\('POST', '/api/v1/map-registry/[a-z]+', )self\.op([,)])", r"\1self.admin\2", text[i:]))

f = 'test_map_upload_resources.py'
p = T / f
text = p.read_text()
assert text.count('self.t.op') >= 6
p.write_text(text.replace('self.t.op', 'self.t.admin'))
print('t1 test account edits applied')
