"""usage:
  python3 -m fleet_server init  --data-dir DIR --secrets-dir DIR --robots ROBOT_USER mock1      (generate tokens, once)
  python3 -m fleet_server serve --data-dir DIR --port 8080 [--bind ADDR ...] [--tailscale]  (default bind: 127.0.0.1)"""
import argparse, os, signal, subprocess, sys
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
    # [12-04] 주행 임무 한 건의 제한 시간. 다른 명령(취소·세션)의 유효 시간 command_ttl_s 와 분리했다. 실제 만료는 제어권(Lease) 만료와 둘 중 이른 쪽.
    mission_ttl_s: float = None            # None 이면 command_ttl_s 를 따른다
    # [12-04] 제어권(Lease) TTL 상한. 기본 300 s 그대로이며 시작 옵션으로만 늘린다.
    lease_max_ttl_s: float = 300.0
    resend_after_s: float = 5.0
    require_operating_mode: bool = False
    require_supervisor_ready: bool = False
    required_services: tuple = ()      # empty -> readiness.REQUIRED_SERVICES
    required_topics: tuple = ()        # empty -> readiness.REQUIRED_TOPICS
    onboard_locked_mapping: bool = False   # [D28] 온보드 Agent의 '모터 출력 잠금 맵핑'을 받는다(기본 꺼짐)
    onboard_navigation: bool = False       # [D28 v5] 온보드 지도 기반 자율주행(NAV) 프로파일을 받는다(기본 꺼짐)
    onboard_nav_unverified: bool = False   # [D28 v5] UNVERIFIED 등록 지도로도 NAV 임무를 허가한다(사용자 결정 필요, 기본 꺼짐)
    onboard_allow_motion: bool = False     # [D28] 모터 출력(ARMED)에서의 온보드 맵핑도 받는다(기본 꺼짐, 사용자 구동 승인)


def main():
    ap = argparse.ArgumentParser(prog='fleet_server'); sub = ap.add_subparsers(dest='cmd', required=True)
    i = sub.add_parser('init'); i.add_argument('--data-dir', required=True); i.add_argument('--secrets-dir', required=True); i.add_argument('--robots', nargs='+', required=True); i.add_argument('--force', action='store_true')
    s = sub.add_parser('serve'); s.add_argument('--data-dir', required=True); s.add_argument('--port', type=int, default=8080); s.add_argument('--bind', action='append', default=[])
    s.add_argument('--tailscale', action='store_true', help='also bind this machine\'s Tailscale IPv4 address (read from `tailscale ip -4`)')
    s.add_argument('--offline-after', type=float, default=6.0)
    s.add_argument('--lease-max-ttl', type=float, default=300.0, help='largest lease TTL an operator may request (300..900 s)')
    s.add_argument('--mission-ttl', type=float, default=120.0, help='seconds a navigate mission may run (30..300; also bounded by the lease expiry)')
    s.add_argument('--onboard-locked-mapping', action='store_true', help='D28: accept mapping from an onboard real Agent only while its motor output is locked (no motion authority)')
    s.add_argument('--onboard-navigation', action='store_true', help='D28: accept the onboard saved-map navigation profile (missions only while localization is CONFIRMED)')
    s.add_argument('--onboard-profile-switching', action='store_true', help='serve both onboard profiles (mapping and navigation) in one run; each Agent still declares exactly one (needs --onboard-locked-mapping and --onboard-navigation)')
    s.add_argument('--onboard-navigation-unverified-maps', action='store_true', help='D28: allow NAV missions on UNVERIFIED registered maps (policy decision; default off)')
    s.add_argument('--onboard-allow-motion', action='store_true', help='D28: also accept onboard mapping while the motor output is ARMED (user drive approval; needs --onboard-locked-mapping and the Agent flag)')
    s.add_argument('--require-operating-mode', action='store_true', help='every robot starts in IDLE and MANUAL/MAPPING/NAVIGATION commands need an explicit mode transition')
    s.add_argument('--visitor-base-url', default=None, help='public https origin of the visitor gateway used in visitor QR codes (never a loopback address)')
    s.add_argument('--require-supervisor-ready', action='store_true', help='Phase 4: MAPPING / NAVIGATION / missions only when the robot supervisor reports READY')
    s.add_argument('--required-services', default='', help='comma list of supervisor services that must be reported (default stack,watchdog,agent)')
    s.add_argument('--required-topics', default='', help='comma list of ROS topics that must be reported fresh (default /scan,/odom)')
    s.add_argument('--video-origin', action='append', default=[], help='origin of the separate video/AI host the dashboard may connect to (e.g. http://127.0.0.1:18172); added to the CSP connect-src. Default: none')
    a = ap.parse_args()
    if a.cmd == 'init':
        for p in init_tokens(a.data_dir, a.secrets_dir, a.robots, a.force): print('token written:', p)
        print('hashes in', os.path.join(a.data_dir, 'auth.json')); return
    addrs = list(dict.fromkeys(a.bind or ['127.0.0.1']))
    if a.tailscale:
        ip = subprocess.run(['tailscale', 'ip', '-4'], capture_output=True, text=True).stdout.split()
        if not ip: sys.exit('tailscale ip -4 returned nothing; not binding Tailscale')
        addrs.append(ip[0])
    if a.onboard_locked_mapping and a.require_operating_mode:
        sys.exit('--onboard-locked-mapping cannot be combined with --require-operating-mode (this profile has no operating-mode selector)')
    if a.onboard_navigation and a.require_operating_mode:
        sys.exit('--onboard-navigation cannot be combined with --require-operating-mode (this profile has no operating-mode selector)')
    # [12-04 통합] 두 프로파일을 한 서버가 받는 것은 명시 옵션이 있을 때만이다. 어느 프로파일인지는 계속 Agent 선언으로 판정하며
    # (mapping._onboard_profile / _onboard_nav_profile 은 서로 배타), 임무·안전 조건은 바뀌지 않는다. 옵션이 없으면 기존처럼 거부한다.
    if a.onboard_profile_switching and not (a.onboard_navigation and a.onboard_locked_mapping):
        sys.exit('--onboard-profile-switching requires both --onboard-locked-mapping and --onboard-navigation')
    if a.onboard_navigation and a.onboard_locked_mapping and not a.onboard_profile_switching:
        sys.exit('--onboard-navigation and --onboard-locked-mapping are mutually exclusive (one onboard profile per server run) unless --onboard-profile-switching is given')
    if a.onboard_navigation_unverified_maps and not a.onboard_navigation:
        sys.exit('--onboard-navigation-unverified-maps requires --onboard-navigation')
    if a.onboard_allow_motion and not (a.onboard_locked_mapping or a.onboard_navigation):
        sys.exit('--onboard-allow-motion requires --onboard-locked-mapping or --onboard-navigation')
    # 범위를 벗어나면(NaN 포함) 시작을 거부한다. 상한 300 s 는 Lease 최대 TTL 과 같다.
    if not 300 <= a.lease_max_ttl <= 900:
        sys.exit('--lease-max-ttl must be 300..900 seconds')
    if not 30 <= a.mission_ttl <= 300:
        sys.exit('--mission-ttl must be 30..300 seconds')
    for x in addrs: check_bind_address(x)                                   # validate BEFORE touching the database (a refused start must not log 'server started')
    db = DB(os.path.join(a.data_dir, 'fleet.db')); fleet = Fleet(db, Cfg(mission_ttl_s=a.mission_ttl, lease_max_ttl_s=a.lease_max_ttl, offline_after_s=a.offline_after, require_operating_mode=a.require_operating_mode, require_supervisor_ready=a.require_supervisor_ready, onboard_locked_mapping=a.onboard_locked_mapping, onboard_allow_motion=a.onboard_allow_motion, onboard_navigation=a.onboard_navigation, onboard_nav_unverified=a.onboard_navigation_unverified_maps,
                             required_services=tuple(x for x in a.required_services.split(',') if x), required_topics=tuple(x for x in a.required_topics.split(',') if x))); auth = Auth(a.data_dir)
    import re
    for o in a.video_origin:
        if not re.fullmatch(r'https?://[A-Za-z0-9.\-]+(:[0-9]{1,5})?', o): sys.exit(f'--video-origin must look like http://host:port, got {o!r}')
    if a.visitor_base_url:
        if not re.fullmatch(r'https?://[A-Za-z0-9.\-]+(:[0-9]{1,5})?', a.visitor_base_url) or re.match(r'https?://(localhost|127\.|0\.0\.0\.0)', a.visitor_base_url, re.I):
            sys.exit('--visitor-base-url must be an http(s) origin reachable by phones, not a loopback address')
    fleet.visitor_base_url = a.visitor_base_url
    from .map_registry import MapRegistry
    reg = MapRegistry(os.path.join(a.data_dir, 'map_registry.db'), os.path.join(a.data_dir, 'map_store'))
    rec = reg.reconcile_storage()
    if rec['corrupted'] or rec['unregistered_bundles']:
        print(f"map_registry reconcile: corrupted={len(rec['corrupted'])} unregistered={len(rec['unregistered_bundles'])}", flush=True)
    srv = Servers(fleet, auth, addrs, a.port, tuple(a.video_origin), map_registry=reg)
    signal.signal(signal.SIGTERM, lambda *_: srv.stop_evt.set()); signal.signal(signal.SIGINT, lambda *_: srv.stop_evt.set())
    print(f'fleet_server {__version__} boot={fleet.boot_id} listening on ' + ', '.join(f'http://{x}:{a.port}/' for x in addrs), flush=True)
    try:
        srv.serve_forever()
    finally:
        reg.close()
    print('stopped', flush=True)


if __name__ == '__main__':
    main()
