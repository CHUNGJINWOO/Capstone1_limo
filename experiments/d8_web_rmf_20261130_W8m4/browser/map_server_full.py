"""[D18 통합 회귀 서버 · 시험 전용] 실제 Fleet 서버 + 건물·층만 있는 빈 Registry(원본·통합본은 화면에서 올린다) + **합성 평가 정책**.

합성 정책(tests/d8_approval_fixture.py)은 이 시험 서버의 Registry 객체에만 켜지고 SIMULATION 범위에만 효력이 있다. 실제 지도 승인이 아니며 로봇·ROS 없음.
사용(격리 namespace 안): map_server_full.py <트리> <작업 폴더> <포트> <원본 폴더> <verified|published> <통합본 폴더>   (방문객 포트 = 포트+1)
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
from fleet_server.__main__ import Cfg                         # noqa: E402
from fleet_server.auth import Auth, Principal, init_tokens    # noqa: E402
from fleet_server.db import DB                                # noqa: E402
from fleet_server.http_api import Servers                     # noqa: E402
from fleet_server.map_registry import MapRegistry, parse_pgm_p5, parse_ros_map_yaml   # noqa: E402
from fleet_server.service import ApiError, Fleet              # noqa: E402

data = work / 'data'
init_tokens(str(data), str(work / 'secrets'), ['limo-01'])
reg = MapRegistry(str(data / 'map_registry.db'), str(data / 'map_store'))
reg.create_facility('ROBOT_USER', '배재대학교(시험 이름)', actor='demo'); reg.create_building('c', 'ROBOT_USER', 'C동', actor='demo')
reg.create_floor('c1', 'c', 'F1-lounge', actor='demo')
yaml, pgm = (bundle / 'map.yaml').read_bytes(), (bundle / 'map.pgm').read_bytes()
probe = MapRegistry(str(work / 'probe.db'), str(work / 'probe_store'))     # 점 고르기 전용(화면에는 보이지 않는다)
probe.create_facility('ROBOT_USER', 'probe', actor='demo'); probe.create_building('c', 'ROBOT_USER', 'c', actor='demo'); probe.create_floor('c1', 'c', 'L1', actor='demo')
mvid = probe.register_map_bundle(floor_id='c1', label='probe', yaml_bytes=yaml, pgm_bytes=pgm, actor='demo', actor_role='admin')['map_version']['map_version_id']
policy = sys.argv[5]
assert policy in ('verified', 'published'), policy
fleet = Fleet(DB(str(data / 'fleet.db')), Cfg(visitor_map_policy='published') if policy == 'published' else Cfg())   # verified는 서버 기본값
assert fleet.visitor_map_policy() == policy
fleet.map_registry = probe
meta, image = parse_ros_map_yaml(yaml), parse_pgm_p5(pgm)
w, h, res, (ox, oy) = image['width'], image['height'], float(meta['resolution']), [float(v) for v in meta['origin'][:2]]
pixels = image['pixel_bytes']
dm = Path(sys.argv[6]) if len(sys.argv) > 6 else None            # 통합 지도(화면에서 올릴 파일). 점 고르기에만 쓴다.
merged = parse_pgm_p5((dm / 'map.pgm').read_bytes())['pixel_bytes'] if dm else pixels
admin = Principal('admin', 'admin')


def free_points():
    """지도 중앙에서 가까운 빈 칸 중 서버의 목표 점검을 통과하는 두 곳(서로 2 m 이상)."""
    order = sorted(((px, py) for py in range(8, h - 8, 4) for px in range(8, w - 8, 4)),
                   key=lambda p: (p[0] - w / 2) ** 2 + (p[1] - h / 2) ** 2)
    found = []
    for px, py in order:
        if any(min(pixels[(py + dy) * w + px + dx], merged[(py + dy) * w + px + dx]) < 250 for dy in range(-5, 6) for dx in range(-5, 6)):
            continue
        x, y = ox + (px + 0.5) * res, oy + (h - py - 0.5) * res
        if any((x - a['x']) ** 2 + (y - a['y']) ** 2 < 4.0 for a in found):
            continue
        ok, _, _ = fleet.check_point({'map_version_id': mvid, 'pgm_sha256': probe.one('SELECT pgm_sha256 FROM map_versions WHERE map_version_id=?',
                                                                                      (mvid,))['pgm_sha256']}, x, y)
        if ok:
            found.append({'x': round(x, 3), 'y': round(y, 3)})
        if len(found) == 2:
            return found
    raise SystemExit('free destination points not found')


points = free_points()


def blocked_point():
    """원본에서는 목적지가 되지만 통합 지도에는 장애물이 더해진 곳."""
    row = probe.one('SELECT pgm_sha256 FROM map_versions WHERE map_version_id=?', (mvid,))
    for i in range(w * h):
        if merged[i] == 0 and pixels[i] >= 250:
            x, y = ox + (i % w + 0.5) * res, oy + (h - i // w - 0.5) * res
            if fleet.check_point({'map_version_id': mvid, 'pgm_sha256': row['pgm_sha256']}, x, y)[0]:
                return {'x': round(x, 3), 'y': round(y, 3)}
    return None


blocked = blocked_point() if dm else None
fleet.map_registry = reg                                                  # 실제 서버가 쓰는 저장소(처음엔 지도 없음)
fx.enable(reg)                                                            # 합성 평가 정책(시험 전용, 이 객체에만)
assert (work / 'secrets/viewer.token').is_file()
link = fleet.create_visitor_link(admin, {'label': 'demo', 'ttl_s': 3600})
srv = Servers(fleet, Auth(str(data)), ['127.0.0.1'], port, map_registry=reg, visitor_port=port + 1, separate_surfaces=True,
              visitor_origin='http://127.0.0.1:%d' % (port + 1))
signal.signal(signal.SIGTERM, lambda *_: srv.stop_evt.set())
threading.Timer(1.0, lambda: (work / 'ready.json').write_text(json.dumps({
    'url': 'http://127.0.0.1:%d' % port, 'visitor_url': 'http://127.0.0.1:%d%s' % (port + 1, link['path']),
    'admin_token_file': str(work / 'secrets/admin.token'), 'floor_id': 'c1', 'building_id': 'c', 'orig_dir': str(bundle),
    'map': {'width': w, 'height': h, 'resolution': res, 'origin_x': ox, 'origin_y': oy}, 'points': points, 'blocked': blocked,
    'dm_dir': str(dm) if dm else None,
    'policy': policy, 'viewer_token_file': str(work / 'secrets/viewer.token'), 'evaluation_body': fx.evaluation_body()}))).start()
print('full demo server up policy=%s points=%s' % (policy, points), flush=True)
srv.serve_forever()
reg.close()
