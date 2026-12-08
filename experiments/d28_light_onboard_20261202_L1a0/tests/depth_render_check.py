"""모의 깊이 영상 → Claude-05 Projector: 낮은 상자(8 cm)가 거리별로 장애물 점이 되는지 확인(ROS 노드 없이). 사용: python3 tests/depth_render_check.py"""
import math
import sys
from pathlib import Path

import numpy as np

H = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(H / 'tests'), str(H / 'perception')]
import mock_world as M                                   # noqa: E402
from builtin_interfaces.msg import Time                  # noqa: E402
from geometry_msgs.msg import Transform                  # noqa: E402
from light_depth.core import Projector, Settings, depth_to_metres   # noqa: E402

cap = {}


class Pub:
    def __init__(self, k):
        self.k = k

    def publish(self, m):
        cap[self.k] = m


class Fake(M.World):
    def __init__(self):
        self.x, self.y, self.th = 1.0, 1.62, 0.0
        self.info_pub, self.img_pub = Pub('info'), Pub('img')

    def dropped(self, name):
        return False

    def get_clock(self):
        class N:
            def to_msg(self):
                return Time()

        class C:
            def now(self):
                return N()
        return C()


R = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
c, s = math.cos(M.PITCH), math.sin(M.PITCH)
Rm = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ R
w = math.sqrt(max(0.0, 1 + Rm[0, 0] + Rm[1, 1] + Rm[2, 2])) / 2
tr = Transform()
tr.translation.x, tr.translation.z = M.CAM_X, M.CAM_Z
tr.rotation.w = w
tr.rotation.x, tr.rotation.y, tr.rotation.z = (Rm[2, 1] - Rm[1, 2]) / (4 * w), (Rm[0, 2] - Rm[2, 0]) / (4 * w), (Rm[1, 0] - Rm[0, 1]) / (4 * w)
wd = Fake()
for dist in (1.0, 0.8, 0.6, 0.45, 0.3, 0.2):
    wd.x = 1.9 - dist - M.CAM_X
    wd.depth()
    m, K = cap['img'], cap['info'].k
    pr = Projector(list(K), m.width, m.height, tr, Settings())
    obs, clr, cnt = pr.process(depth_to_metres(bytes(m.data), m.width, m.height, m.step, m.encoding, False))
    x_box = dist + M.CAM_X
    near = obs[(abs(obs[:, 0] - x_box) < 0.15) & (abs(obs[:, 1]) < 0.25)] if len(obs) else obs
    print(f'box front {dist:4.2f} m (base x {x_box:.2f}): obstacle points {len(obs):5d}, near box {len(near):4d}, z',
          (round(float(near[:, 2].min()), 3), round(float(near[:, 2].max()), 3)) if len(near) else None, 'valid', cnt.get('valid_points'))
