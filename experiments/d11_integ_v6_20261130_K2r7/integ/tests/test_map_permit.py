"""[V6 지도 허가] 게이트의 저장 지도 arm 허가와 Agent 전달. ROS·DDS 없음. 사용: test_map_permit.py <V6 루트>

학습 메모: 서버가 만드는 허가의 지문(PGM에서 계산)과 게이트가 /map 격자에서 계산하는 지문이 같아야 한다.
Agent는 노드 전체를 띄우지 않고 소스에서 함수만 꺼내 실행한다(실제 토픽 전달은 NOT_RUN).
"""
import ast
import json
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

TREE = Path(sys.argv.pop(1)).resolve()
sys.path[:0] = [str(TREE / 'candidate/gate'), str(TREE / 'tests'), str(TREE / 'candidate/fleet_control/server')]
import test_d5_unit as u                                                       # noqa: E402
from goal_gate_core import Grid, MapInfo, map_identity_digest                  # noqa: E402
from fleet_server.map_identity import from_grid, from_pgm, identity_digest     # noqa: E402

AGENT = TREE / 'candidate/fleet_control/agent/limo_robot_agent/limo_robot_agent/distributed_adapter.py'


def saved(grid=None, version='abc'):
    grid = grid or u.world()[0]
    return MapInfo('mv_1', version, grid, False, 'h')


def permit(m, **over):
    return {'v': 1, 'map_version_id': 'mv_1', 'map_id': m.map_id, 'map_version': m.version,
            'identity_sha256': map_identity_digest(m.grid), **over}


def codes(actions):
    return [(a[1]['type'], a[1].get('code')) for a in actions if a[0] == 'event']


class Digest(unittest.TestCase):
    def test_matches_server_for_grid_and_pgm(self):
        rng = np.random.default_rng(7)
        values = np.array([-1, 0, 24, 25, 50, 64, 65, 100], dtype=np.int8)
        data = rng.choice(values, size=(37, 53))
        res, ox, oy = float(np.float32(0.05)), -12.35, 0.0
        gate = map_identity_digest(Grid(res, ox, oy, data))
        flat = [int(v) for v in data.reshape(-1)]
        self.assertEqual(gate, identity_digest(from_grid(flat, 53, 37, res, (ox, oy, 0.0), 'map')))
        # 저장 파일(trinary PGM, 첫 행이 위)에서 서버가 계산한 값과도 같아야 한다. map_server 변환: 254→0, 0→100, 205→-1
        tri = rng.choice(np.array([-1, 0, 100], dtype=np.int8), size=(37, 53))
        pgm = np.select([tri == 0, tri == 100], [254, 0], 205).astype(np.uint8)[::-1].tobytes()
        self.assertEqual(map_identity_digest(Grid(res, ox, oy, tri)),
                         identity_digest(from_pgm(pgm, 53, 37, 0.05, (ox, oy, 0.0), 'map')))

    def test_changes_with_cell_and_origin(self):
        g = u.world()[0]
        other = Grid(g.resolution, g.origin_x, g.origin_y, g.data.copy())
        other.data[0, 0] = 100 if other.data[0, 0] != 100 else 0
        self.assertNotEqual(map_identity_digest(g), map_identity_digest(other))
        self.assertNotEqual(map_identity_digest(g), map_identity_digest(Grid(g.resolution, g.origin_x + 0.05, g.origin_y, g.data)))


class GatePermit(unittest.TestCase):
    def gate(self, m):
        g = u.GoalGate()
        g.update(u.state(map=m), 1.0)
        return g

    def arm(self, g, p, t=1.0):
        return g.arm_request('admin', 'c1', t, p)

    def test_rejections_do_not_arm(self):
        m = saved()
        for bad, code in ((None, 'MAP_PERMIT_REQUIRED'), (permit(m, identity_sha256='0' * 64), 'MAP_PERMIT_MISMATCH'),
                          (permit(m, map_version='zzz'), 'MAP_PERMIT_MISMATCH'), (permit(m, map_id='mv_2'), 'MAP_PERMIT_MISMATCH'),
                          (permit(m, extra='x'), 'MAP_PERMIT_MALFORMED'), (permit(m, v=True), 'MAP_PERMIT_MALFORMED'),
                          ('yes', 'MAP_PERMIT_MALFORMED')):
            g = self.gate(m)
            self.assertIn(('arm_rejected', code), codes(self.arm(g, bad)), code)
            g.update(u.state(map=m), 1.1)
            self.assertIsNone(g.arm, code)

    def test_valid_permit_arms_and_goal_runs_then_map_change_disarms(self):
        m = saved()
        g = self.gate(m)
        self.assertIn(('armed', 'OK'), codes(self.arm(g, permit(m))))
        snap = g.snapshot()
        self.assertEqual((snap['map_permit_api'], snap['map_permit']), (1, permit(m)))
        a = g.request(u.req('s1', map_id='mv_1', map_version='abc'), 1.0)
        g.on_path(a[-1][1], True, u.path(), 1.0)
        self.assertEqual(g.state, u.ACTIVE)
        changed = Grid(m.grid.resolution, m.grid.origin_x, m.grid.origin_y, m.grid.data.copy())
        changed.data[0, :] = 100
        acts = g.update(u.state(map=saved(changed)), 1.1)
        self.assertIsNone(g.arm)
        self.assertIn('cancel_nav', u.kinds(acts))
        self.assertIsNone(g.snapshot()['map_permit'])

    def test_rejected_request_keeps_existing_arm(self):
        m = saved()
        g = self.gate(m)
        self.arm(g, permit(m))
        first = g.arm.arm_id
        self.arm(g, None, 1.1)
        self.assertEqual(g.arm.arm_id, first)
        self.assertIn(('armed', 'ALREADY_ARMED'), codes(self.arm(g, permit(m), 1.2)))

    def test_map_changes_while_pending(self):
        m = saved()
        g = u.GoalGate()
        hold = {'binder': 'HOLD', 'binder_reason': 'NOT_OPENED'}
        g.update(u.state(map=m, edge=hold), 1.0)
        self.arm(g, permit(m))
        self.assertIsNone(g.arm)
        changed = saved(version='CONTENT_CHANGED')
        g.update(u.state(map=changed), 1.2)                 # 조건은 정상이 돼도 지도가 달라 승인하지 않고 대기
        self.assertIsNone(g.arm)
        g.update(u.state(map=changed), 4.2)                 # 승인 대기 시한(3 s) 뒤에는 사유를 남기고 버린다
        self.assertIsNone(g.arm)
        self.assertEqual(g.last_reject, 'ARM_FAILED:MAP_PERMIT_MISMATCH')

    def test_saved_map_arriving_after_permitless_arm_disarms(self):
        g = u.GoalGate()
        g.update(u.state(map=None), 1.0)
        self.arm(g, None)
        self.assertIsNotNone(g.arm)
        g.update(u.state(map=saved()), 1.1)
        self.assertIsNone(g.arm)
        self.assertEqual(g.last_invalidation, 'MAP_PERMIT_REQUIRED')

    def test_live_map(self):
        grid = u.world()[0]
        live = MapInfo('slam-c1', 'live', grid, True, 'h')
        g = self.gate(live)
        self.assertIn(('arm_rejected', 'MAP_PERMIT_ON_LIVE_MAP'), codes(self.arm(g, permit(saved()))))
        self.assertIn(('armed', 'OK'), codes(self.arm(g, None)))


class AgentForward(unittest.TestCase):
    def command(self, payload):
        src = AGENT.read_text()
        fn = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.FunctionDef) and n.name == 'distributed_command')
        env = {'json': json, 'time': time, 'String': lambda data: NS(data=data)}
        exec(compile(ast.Module(body=[fn], type_ignores=[]), str(AGENT), 'exec'), env)
        sent = []
        me = NS(sample=lambda _n: (0.0, {'central_session': 'c1'}), lock=threading.Lock(), ops=[], events=[],
                op_pub=NS(publish=lambda m: sent.append(json.loads(m.data))))
        env['distributed_command'](me, {'payload': payload, 'command_id': 'c_1'}, lambda *a: None)
        return sent[0]

    def test_permit_only_on_arm(self):
        p = permit(saved())
        base = {'central_session': 'c1', 'operator': 'admin', 'map_permit': p}
        self.assertEqual(self.command(dict(base, op='arm'))['map_permit'], p)
        for op in ('disarm', 'mapping_stop', 'confirm_localization'):
            self.assertNotIn('map_permit', self.command(dict(base, op=op)))
        self.assertNotIn('map_permit', self.command({'op': 'arm', 'central_session': 'c1', 'operator': 'admin'}))

    def test_status_keys_forwarded(self):
        self.assertIn("'safety_profile', 'map_permit_api', 'map_permit')", AGENT.read_text())


if __name__ == '__main__':
    unittest.main()
