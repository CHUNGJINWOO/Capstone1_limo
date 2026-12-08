#!/usr/bin/env python3
"""방문객 화면 확인용 모의 서버(ROS·로봇 없음, 127.0.0.1:28491). 합성 VERIFIED 지도·가짜 로봇 'R'(항상 online)·목적지 3개.
임무는 DB 에만 만들어지고 로봇에 전달되지 않는다. --advance 이면 임무 상태를 몇 초 간격으로 EXECUTING→SUCCEEDED 로 바꾼다(화면 확인용 모의).
사용: serve_mock.py <fleet_control 사본> <링크 URL 저장 파일> [--advance]   (Ctrl+C 종료)"""
import sys, threading, time
from pathlib import Path
FC = Path(sys.argv[1]).resolve(); sys.path[:0] = [str(FC / 'server'), str(FC / 'tests')]
import test_phase5_guide as G  # noqa: E402
from fleet_server.auth import Auth, init_tokens  # noqa: E402
from fleet_server import http_api  # noqa: E402

g = G.Guide('test_availability_reasons'); g.setUp(); f = g.f
init_tokens(f'{g.tmp}/data', f'{g.tmp}/secrets', ['R'])
for name, x, y in (('안내데스크', 0.0, 0.0), ('회의실 301', -0.8, 0.6), ('엘리베이터', 0.6, -0.8)):
    g.dest(x=x, y=y, name=name, description='모의 목적지')
f.set_guide_service(G.OPER, {'robot_id': 'R', 'enabled': True})
link = f.create_visitor_link(G.ADMIN, {'label': 'mock', 'ttl_s': 3600})
Path(sys.argv[2]).write_text(f"http://127.0.0.1:28491{link['path']}\n")
srv = getattr(http_api, '_HTTPServer', http_api.ThreadingHTTPServer)(('127.0.0.1', 28491), http_api.make_handler(f, Auth(f'{g.tmp}/data'), map_registry=g.reg)); srv.daemon_threads = True
threading.Thread(target=srv.serve_forever, daemon=True).start()
age = {}
while True:                                          # 가짜 로봇 하트비트와 (선택) 임무 진행 모의
    time.sleep(1); f.robots['R']['state_ts'] = f.robots['R']['last_seen'] = time.time(); f.lease_action('R', G.OPER, 'renew', 300)
    if '--advance' in sys.argv:
        for m in g.db.q("SELECT mission_id, status FROM missions WHERE status IN ('QUEUED','DISPATCHED','ACCEPTED','EXECUTING','CANCELING')"):
            age[m['mission_id']] = n = age.get(m['mission_id'], 0) + 1
            nxt = 'CANCELED' if m['status'] == 'CANCELING' and n > 2 else 'EXECUTING' if n == 4 else 'SUCCEEDED' if n >= 14 else None
            if nxt:
                g.db.x('UPDATE missions SET status=? WHERE mission_id=?', (nxt, m['mission_id']))
    f.guide_tick()
