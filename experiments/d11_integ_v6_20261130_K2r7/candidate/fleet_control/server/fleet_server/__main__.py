"""usage:
  python3 -m fleet_server init  --data-dir DIR --secrets-dir DIR --robots ROBOT_USER mock1      (generate tokens, once)
  python3 -m fleet_server serve --data-dir DIR --port 8080 [--bind ADDR ...] [--tailscale]  (default bind: 127.0.0.1)"""
import argparse, os, re, signal, subprocess, sys
from dataclasses import dataclass
from . import __version__
from .auth import Auth, init_tokens
from .db import DB
from .http_api import Servers, check_bind_address
from .service import Fleet


@dataclass
class Cfg:
    offline_after_s: float = 6.0
    command_ttl_s: float = 120.0
    resend_after_s: float = 5.0
    require_operating_mode: bool = False
    require_supervisor_ready: bool = False
    required_services: tuple = ()      # empty -> readiness.REQUIRED_SERVICES
    distributed_d4: bool = True
    central_goal_gate: bool = False   # D5: Central 목표 게이트 연결. 기본 끔(D4 차단 유지)
    distributed_visitor_guide: bool = False   # 분산 방문객 안내(방문객 요청이 이동 임무가 됨). 기본 끔
    required_topics: tuple = ()        # empty -> readiness.REQUIRED_TOPICS
    visitor_map_policy: str = 'verified'   # [D18] 방문자 지도: verified(기본) | published(관리자 게시 미검증 지도 포함)


def main():
    ap = argparse.ArgumentParser(prog='fleet_server'); sub = ap.add_subparsers(dest='cmd', required=True)
    i = sub.add_parser('init'); i.add_argument('--data-dir', required=True); i.add_argument('--secrets-dir', required=True); i.add_argument('--robots', nargs='+', required=True); i.add_argument('--force', action='store_true')
    s = sub.add_parser('serve'); s.add_argument('--data-dir', required=True); s.add_argument('--port', type=int, default=8080); s.add_argument('--bind', action='append', default=[])
    s.add_argument('--tailscale', action='store_true', help='also bind this machine\'s Tailscale IPv4 address (read from `tailscale ip -4`)')
    s.add_argument('--offline-after', type=float, default=6.0)
    s.add_argument('--require-operating-mode', action='store_true', help='every robot starts in IDLE and MANUAL/MAPPING/NAVIGATION commands need an explicit mode transition')
    s.add_argument('--require-supervisor-ready', action='store_true', help='Phase 4: MAPPING / NAVIGATION / missions only when the robot supervisor reports READY')
    s.add_argument('--required-services', default='', help='comma list of supervisor services that must be reported (default stack,watchdog,agent)')
    s.add_argument('--required-topics', default='', help='comma list of ROS topics that must be reported fresh (default /scan,/odom)')
    s.add_argument('--video-origin', action='append', default=[], help='origin of the separate video/AI host the dashboard may connect to (e.g. http://127.0.0.1:18172); added to the CSP connect-src. Default: none')
    s.add_argument('--visitor-port', type=int, help='방문자 전용 루프백 포트. 미지정 시 방문자 리스너를 시작하지 않음')
    s.add_argument('--visitor-origin', help='QR에 넣을 HTTPS 방문자 origin. 서버 bind와 공개 여부는 바꾸지 않음')
    s.add_argument('--central-goal-gate', action='store_true', help='D5: 분산 목표 게이트에 임무·운영 요청을 연결(격리 시험으로 확인한 구성에서만)')
    s.add_argument('--visitor-map-policy', choices=('verified', 'published'), default='verified',
                   help='방문자에게 보일 층 지도. verified=승인 근거가 있는 VERIFIED만, published=관리자가 게시한 미검증 지도도 표시와 함께')
    s.add_argument('--distributed-visitor-guide', action='store_true',
                   help='분산 구성에서 방문객 목적지 요청을 임무로 만든다(--central-goal-gate 필요, 관리자가 arm 상태에서 서비스를 연 경우만)')
    a = ap.parse_args()
    if getattr(a, 'distributed_visitor_guide', False) and not a.central_goal_gate:
        ap.error('--distributed-visitor-guide requires --central-goal-gate')
    if a.cmd == 'init':
        for p in init_tokens(a.data_dir, a.secrets_dir, a.robots, a.force): print('token written:', p)
        print('hashes in', os.path.join(a.data_dir, 'auth.json')); return
    if a.visitor_port is not None and (not 1 <= a.visitor_port <= 65535 or a.visitor_port == a.port):
        ap.error('visitor-port must be a valid separate loopback port')
    if a.visitor_origin and (a.visitor_port is None or not re.fullmatch(
            r'https://[A-Za-z0-9.-]+(?::[0-9]{1,5})?', a.visitor_origin)):
        ap.error('visitor-origin requires a visitor port and an HTTPS origin')
    addrs = list(dict.fromkeys(a.bind or ['127.0.0.1']))
    if a.tailscale:
        ip = subprocess.run(['tailscale', 'ip', '-4'], capture_output=True, text=True).stdout.split()
        if not ip: sys.exit('tailscale ip -4 returned nothing; not binding Tailscale')
        addrs.append(ip[0])
    for x in addrs: check_bind_address(x)                                   # validate BEFORE touching the database (a refused start must not log 'server started')
    db = DB(os.path.join(a.data_dir, 'fleet.db')); fleet = Fleet(db, Cfg(offline_after_s=a.offline_after, require_operating_mode=a.require_operating_mode, require_supervisor_ready=a.require_supervisor_ready,
                             required_services=tuple(x for x in a.required_services.split(',') if x), required_topics=tuple(x for x in a.required_topics.split(',') if x), central_goal_gate=a.central_goal_gate, distributed_visitor_guide=a.distributed_visitor_guide, visitor_map_policy=a.visitor_map_policy)); auth = Auth(a.data_dir)
    for o in a.video_origin:
        if not re.fullmatch(r'https?://[A-Za-z0-9.\-]+(:[0-9]{1,5})?', o): sys.exit(f'--video-origin must look like http://host:port, got {o!r}')
    from .map_registry import MapRegistry
    reg = MapRegistry(os.path.join(a.data_dir, 'map_registry.db'), os.path.join(a.data_dir, 'map_store'))
    rec = reg.reconcile_storage()
    if rec['corrupted'] or rec['unregistered_bundles']:
        print(f"map_registry reconcile: corrupted={len(rec['corrupted'])} unregistered={len(rec['unregistered_bundles'])}", flush=True)
    srv = Servers(fleet, auth, addrs, a.port, tuple(a.video_origin), map_registry=reg, visitor_port=a.visitor_port, separate_surfaces=True, visitor_origin=a.visitor_origin)
    signal.signal(signal.SIGTERM, lambda *_: srv.stop_evt.set()); signal.signal(signal.SIGINT, lambda *_: srv.stop_evt.set())
    print(f'fleet_server {__version__} boot={fleet.boot_id} listening on ' + ', '.join(f'http://{x}:{a.port}/' for x in addrs), flush=True)
    try:
        srv.serve_forever()
    finally:
        reg.close()
    print('stopped', flush=True)


if __name__ == '__main__':
    main()
