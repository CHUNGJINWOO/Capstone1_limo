"""[Open-RMF 격리 시험] 모의 로봇 쪽: V4 분산 서버(loopback HTTP) + mapping_chain의 실제 게이트 판정 코어·분산 Agent 어댑터 코드 +
움직이는 모의 로봇. ROS를 쓰지 않는다. 사용(격리 namespace 안): mock_side.py <V4 복사본> <작업 폴더> <포트> <모의 지도 yaml>

모의: Edge·odometry·위치추정·경로 계산(직선)·Nav2·로봇의 위치와 배터리. 게이트가 수락해 Nav2에 보낸 목표만 움직이고,
도착하거나 취소된 뒤의 게이트 결과로만 Agent가 종료를 보고한다. 모의 지도(limo_sim_map)는 게이트 격자의 자료일 뿐이며
Fleet에는 게이트가 보고하는 실시간 지도 slam-c1/live가 전달된다. 저장 지도·VERIFIED·게이트 허가를 쓰지 않는다.
"""
import json
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

snap, work, port, map_yaml = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(), int(sys.argv[3]), Path(sys.argv[4]).resolve()
fc = snap / 'candidate/fleet_control'
os.environ['D5_TREE'] = str(snap / 'candidate')
sys.path[:0] = [str(fc / p) for p in ('server', 'agent/limo_robot_agent', 'rmf_adapter', 'tests')] + [str(snap / 'webtests')]

import numpy as np                                               # noqa: E402
import test_d8_connected_flow as flow                            # noqa: E402
from goal_gate_core import Grid, MapInfo, grid_version          # noqa: E402
from fleet_server.auth import Auth, init_tokens                  # noqa: E402
from fleet_server.http_api import Servers                        # noqa: E402

u = flow.u
START = (-2.4, -5.5, 0.0)          # nav graph의 wp_a (Nav2 map 좌표)
SPEED = 0.5                        # m/s, 모의 이동
ROBOT_RADIUS = 0.18
MAX_RUN_S = 285.0


def say(event, **data):
    print(json.dumps({'t': round(time.time(), 2), 'event': event, **data}, ensure_ascii=False), flush=True)


def load_map(path):
    meta = dict(line.split(':', 1) for line in path.read_text().splitlines() if ':' in line)
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'].strip().strip('[]').split(',')[:2]]
    raw = (path.parent / meta['image'].strip()).read_bytes()
    magic, w, h, _, rest = raw.split(maxsplit=4)
    assert magic == b'P5'
    w, h = int(w), int(h)
    pixels = np.frombuffer(rest[-w * h:], np.uint8).reshape(h, w)[::-1]            # 첫 행 = 아래
    data = np.where(pixels >= 250, 0, np.where(pixels <= 50, 100, -1)).astype(np.int8)   # 회색은 미지(더 엄격하게)
    occupied = data == 100
    inflated, r = occupied.copy(), int(math.ceil(ROBOT_RADIUS / res))
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if (dx * dx + dy * dy) * res * res <= ROBOT_RADIUS ** 2:
                inflated |= np.roll(np.roll(occupied, dy, 0), dx, 1)               # 가장자리는 미지라 순환이 영향 없다
    cost = np.where(data < 0, -1, np.where(inflated, 99, 0)).astype(np.int8)
    return Grid(res, ox, oy, data), Grid(res, ox, oy, cost)


class Sim(flow.Connected):
    def __init__(self, grid, cost):
        super().__init__('runTest')
        self.grid, self.cost, self.grid_hash = grid, cost, grid_version(grid)
        self.pose, self.battery = list(START), 90.0

    def gate_input(self):
        state = super().gate_input()
        state['map'] = MapInfo('slam-c1', 'live', self.grid, True, self.grid_hash)
        state['costmap'] = self.cost
        state['localization'] = {'ok': True, 'reason': 'OK', 'age_s': 0.1, 'pose': list(self.pose)}
        state['motion'] = {'odom_age_s': 0.05, 'stationary_s': 0.0 if self.nav_token else 2.0}
        return state

    def state(self):
        report = super().state()
        report['pose'] = {'status': 'OK', 'frame_id': 'map', 'x': self.pose[0], 'y': self.pose[1], 'yaw_rad': self.pose[2]}
        report['battery'] = {'percent': round(self.battery, 1)}
        return report

    def run_actions(self, actions):
        for action in actions:
            if action[0] == 'plan':                                   # 모의 계획: 지금 위치에서 목표까지 직선(게이트가 격자·costmap으로 검사)
                x, y = self.pose[0], self.pose[1]
                points = u.path((x, y), (action[2], action[3]), max(20, int(math.hypot(action[2] - x, action[3] - y) / 0.04)))
                self.run_actions(self.g.on_path(action[1], True, points, self.clock))
                continue
            if action[0] == 'result':
                say('gate_result', command_id=action[1], outcome=action[2], code=action[3])
            if action[0] == 'send_nav':
                active = self.node.active or {}
                say('nav2_accept', mission_id=active.get('mission_id'), command_id=active.get('command_id'), goal=[round(action[2], 3), round(action[3], 3)])
            super().run_actions([action])

    def drive(self, dt):
        if self.cancel_token:                                         # 취소: 그 자리에서 멈춘 뒤 CANCELED로만 끝낸다
            say('nav_end', status='CANCELED', pose=[round(v, 2) for v in self.pose])
            self.nav_ends('CANCELED')
            return
        goal = self.g.goal
        if not self.nav_token or goal is None or goal.token != self.nav_token:
            return
        tx, ty = goal.target
        dx, dy = tx - self.pose[0], ty - self.pose[1]
        distance, step = math.hypot(dx, dy), SPEED * dt
        if distance <= step:
            self.pose = [tx, ty, goal.req.yaw]
            say('nav_end', status='SUCCEEDED', pose=[round(v, 2) for v in self.pose])
            self.nav_ends('SUCCEEDED')
        else:
            self.pose = [self.pose[0] + dx / distance * step, self.pose[1] + dy / distance * step, math.atan2(dy, dx)]
            self.battery = max(20.0, self.battery - 0.02 * dt)


def main():
    sim = Sim(*load_map(map_yaml))
    sim.setUp()
    try:
        status, armed = sim.operate('arm')                            # 주행 승인은 admin이 한다
        assert armed['status'] == 'SUCCEEDED', (status, armed)
        sim.f.lease_action('R', flow.chain.web.baseline.ADMIN, 'release', None)
        auth = work / 'auth'
        init_tokens(str(auth), str(auth / 'secrets'), ['R'])          # 이 실행에서만 쓰는 임시 계정
        server = Servers(sim.f, Auth(str(auth)), ['127.0.0.1'], port, map_registry=sim.fixture.reg)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        ready = {'url': f'http://127.0.0.1:{port}', 'admin_token_file': str(auth / 'secrets/admin.token'),
                 'rmf_token_file': str(auth / 'secrets/rmf-R.token'), 'robot_id': 'R', 'map_id': 'slam-c1', 'map_version': 'live'}
        (work / 'ready.json.tmp').write_text(json.dumps(ready))
        os.replace(work / 'ready.json.tmp', work / 'ready.json')
        say('ready', url=ready['url'], map='slam-c1/live', mock_map=str(map_yaml.name))
        stop = threading.Event()
        signal.signal(signal.SIGTERM, lambda *_: stop.set())
        started = last = time.monotonic()
        while not stop.is_set() and time.monotonic() - started < MAX_RUN_S:
            now = time.monotonic()
            sim.drive(min(now - last, 0.5)); last = now
            sim.step(1)
            time.sleep(0.2)                                           # 게이트의 모의 시계(0.2 s/주기)를 실제 시간에 맞춘다
        say('stopping', armed=sim.g.arm is not None, last_reject=sim.g.last_reject)
        server.stop_evt.set()
    finally:
        sim.doCleanups()


if __name__ == '__main__':
    main()
