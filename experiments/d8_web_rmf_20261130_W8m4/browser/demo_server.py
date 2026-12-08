"""[브라우저 시연 서버] V4 관제 화면·Fleet HTTP 서버 + 실제 게이트 판정 코드·분산 Agent 어댑터 코드(connected_flow) + 모의 로봇.
ROS를 쓰지 않는다. 사용(격리 namespace 안): demo_server.py <V4 복사본> <작업 폴더> <포트> <모의 지도 yaml>

모의: Edge·odometry·위치추정·경로(직선)·Nav2·로봇 위치·지도 저장(시험 코드가 지금의 모의 격자를 파일로 쓴다. map_saver 미실행).
rmf_core/mock_side.py의 모의 로봇을 그대로 쓰며, 주행 승인·맵핑·임무는 화면의 요청으로만 시작한다.
"""
import base64
import hashlib
import json
import os
import signal
import struct
import sys
import threading
import time
import zlib
from pathlib import Path

ARGS = sys.argv[1:5]
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'rmf_core'))
import mock_side                                                  # noqa: E402 — 같은 인자를 읽는다
from mock_side import Servers, Auth, init_tokens                  # noqa: E402

work, port, map_yaml = Path(ARGS[1]).resolve(), int(ARGS[2]), Path(ARGS[3]).resolve()


class DemoSim(mock_side.Sim):
    def pixels(self, free, occupied, unknown):
        data = self.grid.data[::-1]                                # 첫 행 = 위
        out = mock_side.np.full(data.shape, unknown, mock_side.np.uint8)
        out[(data >= 0) & (data < 25)] = free
        out[data >= 65] = occupied
        return out

    def write_map(self, name, free_thresh='0.196'):
        """map_saver_cli가 남기는 것과 같은 이름·형식(모의: 지금의 게이트 격자)."""
        image = self.pixels(254, 0, 205)
        pgm = b'P5\n%d %d\n255\n' % (image.shape[1], image.shape[0]) + image.tobytes()
        yaml = ('image: %s.pgm\nmode: trinary\nresolution: %s\norigin: [%s, %s, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: %s\n'
                % (name, self.grid.resolution, self.grid.origin_x, self.grid.origin_y, free_thresh)).encode()
        (self.dir / (name + '.pgm')).write_bytes(pgm); (self.dir / (name + '.yaml')).write_bytes(yaml)
        files = {name + ext: hashlib.sha256(data).hexdigest() for ext, data in (('.yaml', yaml), ('.pgm', pgm))}
        return {'type': 'save_result', 'ok': True, 'path': str(self.dir / name), 'grid_hash': self.grid_hash[:16], 'files': files}

    def state(self):
        report = super().state()
        # 분산 Agent snapshot()이 보내는 위치 형식 그대로(status·yaw_rad 없음). 값은 모의 로봇의 위치다.
        report['pose'] = {'x': self.pose[0], 'y': self.pose[1], 'yaw': self.pose[2], 'frame_id': 'map', 'age_s': 0.1}
        return report

    def picture(self):
        image = self.pixels(255, 0, 128)
        h, w = image.shape

        def chunk(tag, body):
            return struct.pack('>I', len(body)) + tag + body + struct.pack('>I', zlib.crc32(tag + body) & 0xffffffff)
        rows = b''.join(b'\x00' + image[y].tobytes() for y in range(h))
        png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 0, 0, 0, 0)) + chunk(b'IDAT', zlib.compress(rows)) + chunk(b'IEND', b'')
        meta = {'version': 1, 'width': w, 'height': h, 'resolution': self.grid.resolution, 'origin_x': self.grid.origin_x,
                'origin_y': self.grid.origin_y, 'origin_yaw': 0.0, 'frame_id': 'map'}
        self.f.ingest_map('R', 1, meta, base64.b64encode(png).decode('ascii'))


def main():
    sim = DemoSim(*mock_side.load_map(map_yaml))
    sim.setUp()
    sim.fixture.reg.approval_policies = {}                       # 시험 바탕의 합성 정책을 뺀다: 제품처럼 켜진 평가 정책 없음
    try:
        admin = mock_side.flow.chain.web.baseline.ADMIN
        auth = work / 'auth'
        init_tokens(str(auth), str(auth / 'secrets'), ['R'])        # 이 실행에서만 쓰는 임시 계정
        server = Servers(sim.f, Auth(str(auth)), ['127.0.0.1'], port, map_registry=sim.fixture.reg)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        sim.step(2); sim.picture(); sim.step(1)
        (work / 'ready.json.tmp').write_text(json.dumps({'url': f'http://127.0.0.1:{port}', 'admin_token_file': str(auth / 'secrets/admin.token'),
                                                         'floor_id': sim.floor}))
        os.replace(work / 'ready.json.tmp', work / 'ready.json')
        mock_side.say('ready', note='mock robot, mock Edge/Nav2, test server')
        stop = threading.Event()
        signal.signal(signal.SIGTERM, lambda *_: stop.set())
        started = last = renewed = time.monotonic()
        while not stop.is_set() and time.monotonic() - started < 260:
            now = time.monotonic()
            if now - renewed > 30:                                  # 화면 조작 중에 admin 제어권이 만료되지 않게 연장
                sim.f.lease_action('R', admin, 'acquire', 120); renewed = now
            sim.drive(min(now - last, 0.5)); last = now
            sim.step(1)
            time.sleep(0.2)
        server.stop_evt.set()
    finally:
        sim.doCleanups()


if __name__ == '__main__':
    main()
