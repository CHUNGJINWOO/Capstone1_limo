"""[D18 승인 표시 검증용 서버 · 시험 전용] 실제 Fleet 서버(방문객 정책 기본 verified) + 기록 지도 1개(UNVERIFIED) + **합성 평가 정책**.

합성 정책(candidate/fleet_control/tests/d8_approval_fixture.py)은 이 시험 서버의 Registry 객체에만 켜지고 SIMULATION 범위에만 효력이 있다.
평가만 만들어 두고 승인·폐기는 브라우저가 화면 버튼(실제 API)으로 한다. 실제 지도 승인이 아니며 로봇·ROS 없음. 사용(격리 namespace 안):
  map_server_verify.py <트리> <작업 폴더> <포트> <지도 폴더(map.yaml, map.pgm)> [등록 이름]      (방문객 포트 = 포트+1)
"""
import json
import signal
import sys
import threading
from pathlib import Path

tree, work, port, bundle = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(), int(sys.argv[3]), Path(sys.argv[4]).resolve()
sys.path.insert(0, str(tree / 'candidate/fleet_control/server'))
sys.path.insert(0, str(tree / 'candidate/fleet_control/tests'))
import d8_approval_fixture as fx                              # noqa: E402
from fleet_server import map_approval                         # noqa: E402
from fleet_server.__main__ import Cfg                         # noqa: E402
from fleet_server.auth import Auth, Principal, init_tokens    # noqa: E402
from fleet_server.db import DB                                # noqa: E402
from fleet_server.http_api import Servers                     # noqa: E402
from fleet_server.map_registry import MapRegistry, parse_pgm_p5, parse_ros_map_yaml   # noqa: E402
from fleet_server.service import Fleet                        # noqa: E402

data = work / 'data'
init_tokens(str(data), str(work / 'secrets'), ['limo-01'])
reg = MapRegistry(str(data / 'map_registry.db'), str(data / 'map_store'))
reg.create_facility('ROBOT_USER', '배재대학교(시험 이름)', actor='demo'); reg.create_building('c', 'ROBOT_USER', 'C동', actor='demo')
reg.create_floor('c1', 'c', 'F1-lounge', actor='demo')
yaml, pgm = (bundle / 'map.yaml').read_bytes(), (bundle / 'map.pgm').read_bytes()
mvid = reg.register_map_bundle(floor_id='c1', label=sys.argv[5] if len(sys.argv) > 5 else 'c103_lounge_real_20261119', yaml_bytes=yaml,
                               pgm_bytes=pgm, actor='demo', actor_role='admin')['map_version']['map_version_id']
fleet = Fleet(DB(str(data / 'fleet.db')), Cfg())              # 방문객 지도 정책을 주지 않는다: 서버 기본값(verified)
assert fleet.visitor_map_policy() == 'verified'
fleet.map_registry = reg
meta, image = parse_ros_map_yaml(yaml), parse_pgm_p5(pgm)
w, h, res, (ox, oy) = image['width'], image['height'], float(meta['resolution']), [float(v) for v in meta['origin'][:2]]
pixels = image['pixel_bytes']
admin = Principal('admin', 'admin')


def free_points():
    """지도 중앙에서 가까운 빈 칸 중 서버의 목표 점검을 통과하는 두 곳(서로 2 m 이상)."""
    sha = reg.one('SELECT pgm_sha256 FROM map_versions WHERE map_version_id=?', (mvid,))['pgm_sha256']
    order = sorted(((px, py) for py in range(8, h - 8, 4) for px in range(8, w - 8, 4)),
                   key=lambda p: (p[0] - w / 2) ** 2 + (p[1] - h / 2) ** 2)
    found = []
    for px, py in order:
        if any(pixels[(py + dy) * w + px + dx] < 250 for dy in range(-5, 6) for dx in range(-5, 6)):
            continue
        x, y = ox + (px + 0.5) * res, oy + (h - py - 0.5) * res
        if any((x - a['x']) ** 2 + (y - a['y']) ** 2 < 4.0 for a in found):
            continue
        if fleet.check_point({'map_version_id': mvid, 'pgm_sha256': sha}, x, y)[0]:
            found.append({'x': round(x, 3), 'y': round(y, 3)})
        if len(found) == 2:
            return found
    raise SystemExit('free destination points not found')


points = free_points()
fx.enable(reg)                                                # 합성 평가 정책(시험 전용, 이 객체에만)
evaluation = map_approval.request_evaluation(reg, mvid, 'unit-admin', fx.evaluation_body())
assert evaluation['verdict'] == 'PASS', evaluation
link = fleet.create_visitor_link(admin, {'label': 'demo', 'ttl_s': 3600})
srv = Servers(fleet, Auth(str(data)), ['127.0.0.1'], port, map_registry=reg, visitor_port=port + 1, separate_surfaces=True,
              visitor_origin='http://127.0.0.1:%d' % (port + 1))
signal.signal(signal.SIGTERM, lambda *_: srv.stop_evt.set())
threading.Timer(1.0, lambda: (work / 'ready.json').write_text(json.dumps({
    'url': 'http://127.0.0.1:%d' % port, 'visitor_url': 'http://127.0.0.1:%d%s' % (port + 1, link['path']),
    'admin_token_file': str(work / 'secrets/admin.token'), 'floor_id': 'c1', 'building_id': 'c', 'map_version_id': mvid,
    'map': {'width': w, 'height': h, 'resolution': res, 'origin_x': ox, 'origin_y': oy}, 'points': points}))).start()
print('verify demo server up points=%s evaluation=%s' % (points, evaluation['verdict']), flush=True)
srv.serve_forever()
reg.close()
