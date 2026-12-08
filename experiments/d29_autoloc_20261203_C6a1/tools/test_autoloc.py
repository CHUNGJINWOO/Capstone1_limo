"""탐색기 단위 시험(합성 지도). 실행: python3 -s -B -m unittest -v test_autoloc"""
import math, unittest
import numpy as np
from autoloc import Localizer, wrap

RES = 0.05
BEAMS = np.linspace(-math.radians(110), math.radians(110), 244)


def blank(w, h):
    occ = np.zeros((int(h/RES), int(w/RES)), bool); return occ


def box(occ, x0, y0, x1, y1):
    occ[int(y0/RES):int(y1/RES)+1, int(x0/RES):int(x1/RES)+1] = True


def walls(occ):
    occ[:2] = occ[-2:] = True; occ[:, :2] = occ[:, -2:] = True


def scan(occ, x, y, yaw, noise=0.01, seed=1):
    d = np.arange(0.02, 12.0, RES/2); a = yaw+BEAMS
    c = ((x+np.outer(np.cos(a), d))/RES).astype(int); r = ((y+np.outer(np.sin(a), d))/RES).astype(int)
    ins = (c >= 0) & (c < occ.shape[1]) & (r >= 0) & (r < occ.shape[0]); hit = np.zeros(c.shape, bool); hit[ins] = occ[r[ins], c[ins]]
    out = np.where(hit.any(1), d[hit.argmax(1)], np.inf)
    return out+np.random.default_rng(seed).normal(0, noise, out.size)


def asym_room():
    o = blank(10, 8); walls(o); box(o, 2, 5.5, 3, 8); box(o, 7, 0, 7.4, 2.2); box(o, 8.5, 4, 8.9, 4.4); box(o, 4.8, 3.6, 5.0, 4.6); return o


def corridor():
    o = blank(30, 3); o[:2] = o[-2:] = True; o[:, :2] = o[:, -2:] = True; return o


def twin_rooms():
    a = blank(8, 6); walls(a); box(a, 1.5, 4, 2.5, 6); box(a, 5, 0, 5.4, 1.6)
    o = np.zeros((a.shape[0], a.shape[1]*2+20), bool); o[:, :a.shape[1]] = a; o[:, a.shape[1]+20:] = a; return o


def loc(o, **kw):
    return Localizer(o, ~o, RES, (0.0, 0.0, 0.0), base_laser=(0.103, 0.0, 0.0), **kw)


def go(L, r, **kw):
    return L.locate(r, BEAMS[0], BEAMS[1]-BEAMS[0], **kw)


class T(unittest.TestCase):
    def test_unique_in_asymmetric_room(self):
        o = asym_room(); res = go(loc(o), scan(o, 3.2, 2.4, 0.7))
        self.assertEqual(res['status'], 'UNIQUE', res['reason'])
        b = res['best']                                  # base 자세 = laser 자세 - 0.103 m 전방
        self.assertLess(math.hypot(b['x']-(3.2-0.103*math.cos(0.7)), b['y']-(2.4-0.103*math.sin(0.7))), 0.08)
        self.assertLess(abs(wrap(b['yaw']-0.7)), math.radians(2))

    def test_long_corridor_is_not_unique(self):
        o = corridor(); res = go(loc(o), scan(o, 15.0, 1.4, 0.0))
        self.assertNotEqual(res['status'], 'UNIQUE', res['reason'])

    def test_twin_rooms_ambiguous(self):
        o = twin_rooms(); res = go(loc(o), scan(o, 2.8, 2.6, 0.4))
        self.assertEqual(res['status'], 'AMBIGUOUS', res['reason'])

    def test_wrong_map_rejected(self):
        res = go(loc(corridor()), scan(asym_room(), 3.2, 2.4, 0.7))
        self.assertNotEqual(res['status'], 'UNIQUE', res['reason'])

    def test_too_few_beams(self):
        r = np.full(244, np.inf); r[:30] = 2.0
        self.assertEqual(go(loc(asym_room()), r)['status'], 'NO_MATCH')

    def test_all_nan_and_zero(self):
        for r in (np.full(244, np.nan), np.zeros(244)):
            self.assertEqual(go(loc(asym_room()), r)['status'], 'NO_MATCH')

    def test_hint_outside_truth_never_unique_correct(self):
        o = asym_room(); res = go(loc(o), scan(o, 3.2, 2.4, 0.7), hint=(8.0, 6.5, 0.8))
        self.assertNotEqual(res['status'], 'UNIQUE', res['reason'])

    def test_rotated_origin_refused(self):
        with self.assertRaises(ValueError):
            Localizer(asym_room(), ~asym_room(), RES, (0, 0, 0.3))


if __name__ == '__main__':
    unittest.main()
