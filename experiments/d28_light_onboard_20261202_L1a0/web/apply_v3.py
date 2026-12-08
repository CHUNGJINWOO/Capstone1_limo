#!/usr/bin/env python3
"""[D28 v3] 로그인 실패 한도를 사람 경로와 Agent 경로로 분리 + LiDAR OK 전 START·RESUME 비활성(화면). 사용: apply_v3.py <v2를 복사한 폴더>
Agent 코드는 바꾸지 않는다."""
import sys
from pathlib import Path
root = Path(sys.argv[1])
S = root / 'server/fleet_server'


def sub(path, old, new):
    s = path.read_text()
    assert s.count(old) == 1, (path.name, old[:70], s.count(old))
    path.write_text(s.replace(old, new))


A = S / 'auth.py'
sub(A, """        self.fail = defaultdict(deque)                      # ip -> timestamps of recent failures
""", """        # (Agent 경로 여부, ip) -> 최근 실패 시각. 사람 경로와 Agent 경로의 실패 한도를 따로 센다(각각 같은 문턱 10회/60 s).
        # 이유: SSH 터널을 쓰면 브라우저와 Agent가 모두 127.0.0.1이라, 한 묶음이면 사람의 로그인 실수가 정상 Agent까지 막아 맵핑이 멈춘다.
        self.fail = defaultdict(deque)
""")
sub(A, """    def locked_out(self, ip: str, limit=10, window=60.0) -> bool:
        q = self.fail[ip]; now = time.time()
""", """    def locked_out(self, ip: str, limit=10, window=60.0, agent_path=False) -> bool:
        q = self.fail[(agent_path, ip)]; now = time.time()
""")
sub(A, """    def authenticate(self, header: str, ip: str = ''):""", """    def record_failure(self, ip: str, agent_path=False):
        self.fail[(agent_path, ip)].append(time.time())

    def authenticate(self, header: str, ip: str = '', agent_path=False):
        # 묶음은 요청 '경로'로만 정한다(토큰을 보기 전에 정해진다). Agent 경로(/agent/...)에서는 agent 역할 토큰만 성공한다.
        # 사람 토큰이 맞아도 틀린 토큰과 똑같이 401 + Agent 묶음 실패로 처리하므로, Agent 묶음으로 사람 토큰을 추측해 확인할 수 없다.""")
sub(A, """        if found is None:
            self.fail[ip].append(time.time()); return None
""", """        if found is None or (agent_path and found['role'] != 'agent'):
            self.record_failure(ip, agent_path); return None
""")
H = S / 'http_api.py'
sub(H, """        def _principal(self):
            ip = self.client_address[0]
            if auth.locked_out(ip): raise ApiError(429, 'locked_out', 'too many failed authentications; try again later')
            p = auth.authenticate(self.headers.get('Authorization', ''), ip)
""", """        def _principal(self, agent_path=False):
            ip = self.client_address[0]
            if auth.locked_out(ip, agent_path=agent_path): raise ApiError(429, 'locked_out', 'too many failed authentications; try again later')
            p = auth.authenticate(self.headers.get('Authorization', ''), ip, agent_path=agent_path)
""")
sub(H, """                if e.status == 401: auth.fail[ip].append(time.time())
""", """                if e.status == 401: auth.record_failure(ip)               # 방문객은 사람 묶음
""")
sub(H, """            p = self._principal()
""", """            # 경로 라우팅에 쓰는 같은 문자열로 묶음을 정한다: /agent/ 로 분류된 요청은 /agent/ 처리기에만 닿는다.
            p = self._principal(agent_path=sub.startswith('/agent/'))
""")
J = S / 'static/mapping_panel.js'
sub(J, """      else if ((a === 'START' || a === 'RESUME') && ctx.operatingMode && ctx.operatingMode !== 'MAPPING') why = `운용 모드가 ${ctx.operatingMode} — 먼저 MAPPING으로 전환`;
""", """      else if ((a === 'START' || a === 'RESUME') && ctx.operatingMode && ctx.operatingMode !== 'MAPPING') why = `운용 모드가 ${ctx.operatingMode} — 먼저 MAPPING으로 전환`;
      else if ((a === 'START' || a === 'RESUME') && ctx.lidarWait) why = `LiDAR 상태 OK 대기 중(현재 ${ctx.lidarWait})`;
""")
sub(J, """      operatingMode: robot && robot.operating_mode ? robot.operating_mode.mode : null,
    };
""", """      operatingMode: robot && robot.operating_mode ? robot.operating_mode.mode : null,
      lidarWait: lidarWait(robot),
    };
""")
sub(J, """  function motorOutput(robot) {""", """  /** [D28 v3] 온보드: Agent의 첫 LiDAR 보고가 OK가 되기 전의 START·RESUME은 서버가 거부하므로 화면에서 먼저 막는다. null = 대기 아님.
      판정 문턱은 서버 것 그대로다(여기서는 보고된 status만 본다). */
  function lidarWait(robot) {
    if (!isOnboard(robot)) return null;
    const status = robot.state && robot.state.lidar && robot.state.lidar.status;
    return status === 'OK' ? null : (status || '미수신');
  }

  function motorOutput(robot) {""")
sub(J, "  return { isOnboard, motorOutput, ", "  return { isOnboard, lidarWait, motorOutput, ")
print('applied v3')
