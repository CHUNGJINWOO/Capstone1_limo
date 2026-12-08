"""[안내 웹페이지 모의 시연 서버 · 시험 전용] 방문객 페이지 → 목적지 요청 → 게이트 판정 코드 → 모의 로봇.

**제품에서는 닫혀 있는 흐름이다.** 이 파일의 프로세스 안에서만 다음을 가정한다. 제품 코드·설정은 바꾸지 않는다.
  - 합성 평가 정책으로 만든 지도 승인(tests/d8_approval_fixture.prove, 실제 평가 아님)
  - 게이트의 지도 승인 확인이 있다는 가정(allow_gate_permit, 시험 바탕이 건다. 게이트에는 그 기능이 없다)
  - 게이트 안전 프로파일 'mock'(시뮬레이션 환경)
  - 분산 방문객 안내 설정 켬(cfg.distributed_visitor_guide)
ROS를 쓰지 않는다. 사용(격리 namespace 안): guide_server.py <V5 복사본> <작업 폴더> <포트> <모의 지도 yaml>  (방문객 포트 = 포트+1)
"""
import base64
import json
import os
import signal
import sys
import threading
import time
from pathlib import Path

ARGS = sys.argv[1:5]
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'rmf_core'))
import mock_side                                                  # noqa: E402 — 같은 인자를 읽는다
from mock_side import Servers, Auth, init_tokens                  # noqa: E402
import d8_approval_fixture                                        # noqa: E402
import test_d5_v2_map as saved_map_test                           # noqa: E402 — 시험의 PNG 형식(저장 지도 격자 올리기)
from fleet_server.map_registry import parse_pgm_p5                # noqa: E402

work, port = Path(ARGS[1]).resolve(), int(ARGS[2])
mock_side.SPEED = 0.25                                            # 화면에서 이동·취소를 볼 수 있게 느리게
DESTINATIONS = (('안내 데스크', '모의 목적지 1', -3.4, -3.0), ('회의실', '모의 목적지 2', -3.07, -0.83))


class GuideSim(mock_side.Sim):
    saved = None

    def gate_input(self):
        state = super().gate_input()
        if self.saved:                                            # 모의 Central: 선택한 저장 지도를 불러온 상태
            state['map'] = mock_side.MapInfo(self.saved[0], self.saved[1], self.grid, False, self.grid_hash)
        return state

    def state(self):
        report = super().state()
        report['distributed']['central']['goal_gate']['safety_profile'] = {          # 시험 전용: 시뮬레이션 환경
            'profile': 'mock', 'drive_allowed_by_profile': True, 'required': [], 'evidence': {}}
        report['pose'] = {'x': self.pose[0], 'y': self.pose[1], 'yaw': self.pose[2], 'frame_id': 'map', 'age_s': 0.1}
        return report


def register_saved_map(sim):
    np, data = mock_side.np, sim.grid.data[::-1]                  # 첫 행 = 위
    image = np.full(data.shape, 205, np.uint8)
    image[(data >= 0) & (data < 25)] = 254
    image[data >= 65] = 0
    pgm = b'P5\n%d %d\n255\n' % (image.shape[1], image.shape[0]) + image.tobytes()
    yaml = ('image: map.pgm\nmode: trinary\nresolution: %s\norigin: [%s, %s, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
            % (sim.grid.resolution, sim.grid.origin_x, sim.grid.origin_y)).encode()
    reg = sim.fixture.reg
    mvid = reg.register_map_bundle(floor_id=sim.floor, label='guide_demo_synthetic', yaml_bytes=yaml, pgm_bytes=pgm,
                                   source_mode='SLAM_SAVED_BUNDLE', actor='demo', actor_role='admin')['map_version']['map_version_id']
    reg.link_map_version_area(mvid, 'ar1', actor='demo')
    reg.verify_map_version(mvid, status='VERIFIED', evidence={'method': 'unit'}, actor='demo', actor_role='admin', reason='synthetic test only')
    d8_approval_fixture.prove(reg, mvid)                          # 시험 전용 합성 승인
    return mvid


def main():
    sim = GuideSim(*mock_side.load_map(Path(ARGS[3]).resolve()))
    sim.setUp()
    try:
        admin = mock_side.flow.chain.web.baseline.ADMIN
        reg = sim.fixture.reg
        mvid = register_saved_map(sim)
        sim.step(2)
        sim.f.request_central_map('R', admin, {'action': 'select', 'map_version_id': mvid, 'lease_epoch': sim.f.lease_view('R')['epoch']})
        record = sim.f.central_map_selection('R')
        sim.saved = (record['central_map_id'], record['central_map_version'])
        sim.central.update(slam='SAVED_MAP', map_id=sim.saved[0], map_version=sim.saved[1], localization='CONFIRMED')
        sim.step(3)
        picture = parse_pgm_p5(reg.read_bundle_file(mvid, 'map.pgm'))
        meta = {'version': 1, 'width': picture['width'], 'height': picture['height'], 'resolution': sim.grid.resolution,
                'origin_x': sim.grid.origin_x, 'origin_y': sim.grid.origin_y, 'origin_yaw': 0.0, 'frame_id': 'map',
                'map_id': sim.saved[0], 'map_version': sim.saved[1]}
        png = saved_map_test.png(picture['width'], picture['height'], picture['canonical_bytes'])
        sim.f.ingest_map('R', 1, meta, base64.b64encode(png).decode('ascii'))
        sim.step(3)
        view = sim.f.central_map_view('R')
        assert view['state'] == 'READY', view
        status, armed = sim.operate('arm')                        # 관리자 arm
        assert armed['status'] == 'SUCCEEDED', (status, armed)
        sim.f.cfg.distributed_visitor_guide = True                # 시험 객체에서만
        for name, text, x, y in DESTINATIONS:
            sim.f.upsert_destination(admin, {'name': name, 'description': text, 'map_version_id': mvid, 'x': x, 'y': y, 'area_id': 'ar1'})
        sim.f.set_guide_service(admin, {'robot_id': 'R', 'enabled': True})
        sim.step(2)
        listed = sim.f.destinations()
        assert len(listed) == len(DESTINATIONS) and all(d['available'] for d in listed), [(d['name'], d.get('reason')) for d in listed]
        link = sim.f.create_visitor_link(admin, {'label': 'demo', 'ttl_s': 3600})
        auth = work / 'auth'
        init_tokens(str(auth), str(auth / 'secrets'), ['R'])      # 이 실행에서만 쓰는 임시 계정
        server = Servers(sim.f, Auth(str(auth)), ['127.0.0.1'], port, map_registry=reg, visitor_port=port + 1)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        (work / 'ready.json.tmp').write_text(json.dumps({'url': f'http://127.0.0.1:{port}', 'admin_token_file': str(auth / 'secrets/admin.token'),
                                                         'visitor_url': f'http://127.0.0.1:{port + 1}{link["path"]}'}))
        os.replace(work / 'ready.json.tmp', work / 'ready.json')
        mock_side.say('ready', note='TEST ONLY: synthetic map approval, gate permit assumed, mock profile, mock robot')
        stop = threading.Event()
        signal.signal(signal.SIGTERM, lambda *_: stop.set())
        started = last = renewed = time.monotonic()
        while not stop.is_set() and time.monotonic() - started < 260:
            now = time.monotonic()
            if now - renewed > 30:
                sim.f.lease_action('R', admin, 'acquire', 120); renewed = now
            sim.drive(min(now - last, 0.5)); last = now
            sim.step(1)
            time.sleep(0.2)
        mock_side.say('stopping', requests=[(r['status'], r['reason']) for r in sim.f.guide_requests()])
        server.stop_evt.set()
    finally:
        sim.doCleanups()


if __name__ == '__main__':
    main()
