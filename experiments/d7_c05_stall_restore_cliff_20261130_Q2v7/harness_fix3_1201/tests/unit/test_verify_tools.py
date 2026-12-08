"""3차 보완(외형 두 가지·공백 하한·벽 접촉·기록 누락·지도 평가)의 단위 확인(ROS·Gazebo 없음).
실행: D5_TEST_TMP=<임시 폴더> python3 -s -B tests/unit/test_verify_tools.py   (임시 파일은 지우지 않는다)"""
import json
import math
import os
import random
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tests/gazebo'))
sys.path.insert(0, str(ROOT))
import contact_judge as J  # noqa: E402
import geom2d as G  # noqa: E402
import map_eval as M  # noqa: E402
import run_data  # noqa: E402
import stream_check as S  # noqa: E402
import world_geom as W  # noqa: E402

T0 = 1000.0
SIM, REAL = G.OUTLINES['sim'], G.OUTLINES['real']


def tmp():
    return Path(tempfile.mkdtemp(prefix='verify_', dir=os.environ.get('D5_TEST_TMP') or None))


def straight(x0, x1, y=0.0, yaw=0.0, speed=0.1, dt=0.02, hold=1.0):
    """x0→x1을 speed로 가고 hold초 서 있는 참값."""
    n = int(round(abs(x1 - x0) / speed / dt))
    rows = [[T0 + i * dt, x0 + (x1 - x0) * i / n, y, yaw, 0.0, 0.0] for i in range(n + 1)]
    end = rows[-1][0]
    return rows + [[end + dt * (i + 1), x1, y, yaw, 0.0, 0.0] for i in range(int(hold / dt))]


class Geometry(unittest.TestCase):
    def test_distance_matches_brute_force(self):
        random.seed(5)
        for _ in range(300):
            seg = np.array([[random.uniform(-1, 1) for _ in range(4)]])
            x, y, a = random.uniform(-.3, .3), random.uniform(-.3, .3), random.uniform(-3.2, 3.2)
            got = G.distances(seg, x, y, a, REAL)[0]
            t = np.linspace(0, 1, 4001)
            p = seg[0, :2] + t[:, None] * (seg[0, 2:] - seg[0, :2]) - [x, y]
            c, s = math.cos(a), math.sin(a)
            u, v = c * p[:, 0] + s * p[:, 1], -s * p[:, 0] + c * p[:, 1]
            want = np.hypot(np.maximum(np.maximum(REAL[0] - u, u - REAL[1]), 0),
                            np.maximum(np.maximum(REAL[2] - v, v - REAL[3]), 0)).min()
            self.assertAlmostEqual(got, want, delta=0.001)

    def test_box_inside_and_enclosing(self):
        self.assertEqual(G.box_separation(0, 0, 0, 0.0, 0.0, 0.5, SIM), 0.0)         # 로봇이 상자 안
        self.assertEqual(G.box_separation(0, 0, 0, 0.0, 0.0, 0.01, SIM) > 0, False)  # 작은 상자가 로봇 안

    def test_outlines_from_repository_model(self):
        self.assertAlmostEqual(REAL[1] - REAL[0], 0.322, places=4)       # 제조사 문서의 전체 치수
        self.assertAlmostEqual(REAL[3] - REAL[2], 0.220, places=4)
        self.assertGreater(G.corner_radius(REAL), 0.19)      # 실차 크기 모서리는 robot_radius 0.18 + 여유 0.01보다 멀다


class DualOutline(unittest.TestCase):
    def judge(self, rows):
        return J.evaluate((rows, None), (1.0, 0.0), 0.15, T0, rows[-1][0])

    def test_front_gap_real_is_closer(self):
        r = self.judge(straight(0.2, 1.0 - 0.15 - 0.145 - 0.020))          # sim 앞 간격 0.020, real 0.006
        self.assertEqual((r['outlines']['sim']['status'], r['outlines']['real']['status'], r['status']), ('CLEAR', 'NEAR', 'NEAR'))
        self.assertFalse(J.check_ok(r))

    def test_backing_real_contact_only(self):
        rows = straight(0.2, 1.0 - 0.15 - 0.145 - 0.016, yaw=math.pi)      # 뒤로: real 뒤는 18 mm 더 길다(간격 -0.002)
        r = self.judge(rows)
        self.assertEqual((r['outlines']['sim']['status'], r['outlines']['real']['status'], r['status']), ('CLEAR', 'CONTACT', 'CONTACT'))

    def test_clear_both(self):
        r = self.judge(straight(0.2, 0.6))
        self.assertTrue(J.check_ok(r), r)

    def test_gap_makes_uncertain(self):
        rows = straight(0.2, 0.675, dt=0.02)                               # 최종 sim 간격 0.030
        self.assertTrue(J.check_ok(self.judge(rows)))
        near = [r for r in rows if not (rows[-1][0] - 0.9 < r[0] < rows[-1][0] - 0.5)]   # 가까운 곳에서 0.4 s 공백
        r = self.judge(near)
        self.assertEqual(r['status'], 'UNCERTAIN_GAP', r)
        self.assertGreater(r['separation_m'], J.CLEAR_MIN_M)
        self.assertFalse(J.check_ok(r))
        self.assertFalse(J.boxes_ok([r]))

    def test_still_gap_is_not_penalised_but_moving_gap_is(self):
        a = [0.0, 0.0, 0.0, 0.0]
        self.assertEqual(J.unseen_s(a, [1.2, 0.0, 0.0, 0.0]), J.STILL_DT_S)
        for b in ([0.4, 0.01, 0.0, 0.0], [0.4, 0.0, 0.0, 0.05]):
            self.assertAlmostEqual(J.unseen_s(a, b), 0.4)

    def test_old_style_result_is_not_a_pass(self):
        self.assertFalse(J.check_ok({'status': 'CLEAR', 'separation_m': 0.5}))   # 외형별 결과가 없는 옛 형식


class RequestedBoxes(unittest.TestCase):
    def test_only_explicit_failure_is_excluded(self):
        d = tmp()
        (d / 'ctl').mkdir()
        replies = {1: 'data: true', 2: 'data: false', 3: None, 4: '', 5: 'Service call timed out', 6: 'data: false\ndata: true'}
        for n, reply in replies.items():
            (d / 'ctl' / ('box.%d.request' % n)).write_text('x')
            if reply is not None:
                (d / 'ctl' / ('box.%d.done' % n)).write_text(reply)
        self.assertEqual(run_data.requested_boxes(d), {1, 3, 4, 5, 6})


class Streams(unittest.TestCase):
    def make(self, **over):
        d = tmp()
        times = [T0 + 0.1 * i for i in range(121)]                          # 1000 … 1012
        csv = lambda ts, tail='0.0,0.0,0.0': ''.join('%.3f,%s\n' % (t, tail) for t in ts)
        files = {'gt.csv': csv(times), 'locked.csv': csv(times, '0.0,0.0'), 'raw.csv': csv(times, '0.0,0.0'),
                 'odom_lidar.csv': csv(times), 'gate_status.csv': ''.join('%.3f\t{}\n' % t for t in times),
                 'net_status.jsonl': '{}\n', 'frontiers.jsonl': '{}\n', 'central_automap.log': 'x\n',
                 'automap_gate_log.jsonl': '{}\n',
                 'driver_topics.jsonl': ''.join(json.dumps({'t': t, 'topic': k, 'data': {}}) + '\n' for t in times for k in ('gate', 'edge', 'central'))}
        files.update({k.replace('__', '.'): v for k, v in over.items()})
        for name, text in files.items():
            if text is not None:
                (d / name).write_text(text)
        return d, times, csv

    def status(self, d, window=(T0 + 1, T0 + 10)):
        r = S.check_run(d, window)
        return r, {k: v['status'] for k, v in r['streams'].items() if v['status'] != 'OK'}

    def test_complete(self):
        d, *_ = self.make()
        r, bad = self.status(d)
        self.assertEqual((r['complete'], bad), (True, {}), r)

    def test_each_loss_kind(self):
        _, times, csv = self.make()
        cases = ((dict(odom_lidar__csv=None), {'odom_lidar': 'MISSING'}),
                 (dict(odom_lidar__csv=''), {'odom_lidar': 'EMPTY'}),
                 (dict(raw__csv='abc\n'), {'raw_cmd': 'BROKEN'}),
                 (dict(locked__csv=csv(times[:50], '0.0,0.0')), {'locked_cmd': 'ENDS_EARLY'}),
                 (dict(locked__csv=csv(times[40:], '0.0,0.0')), {'locked_cmd': 'LATE_START'}),
                 (dict(odom_lidar__csv=csv(times[:40] + times[60:])), {'odom_lidar': 'GAP'}),
                 (dict(odom_lidar__csv=csv(times[:5] + times[-3:])), {'odom_lidar': 'GAP'}),
                 (dict(gate_status__csv='1000.0\t{"cut\n'), {'gate_status': 'BROKEN'}),
                 (dict(net_status__jsonl=None), {'net_status': 'MISSING'}))
        for over, want in cases:
            d, *_ = self.make(**over)
            r, bad = self.status(d)
            self.assertEqual((r['complete'], bad), (False, want), over.keys())

    def test_one_topic_stops(self):
        _, times, _ = self.make()
        text = ''.join(json.dumps({'t': t, 'topic': k, 'data': {}}) + '\n' for t in times for k in ('gate', 'edge', 'central')
                       if not (k == 'central' and t > T0 + 4))
        d, *_ = self.make(driver_topics__jsonl=text)
        r, bad = self.status(d)
        self.assertEqual(bad, {'driver_central': 'ENDS_EARLY'})

    def test_motion_after_end_and_no_window(self):
        _, times, csv = self.make()
        moving = ''.join('%.3f,%.3f,0.0,0.0\n' % (t, max(0.0, t - (T0 + 10)) * 0.1) for t in times)
        d, *_ = self.make(gt__csv=moving)
        r, _ = self.status(d)
        self.assertTrue(r['after_end']['flag'])
        self.assertFalse(r['complete'])
        d, *_ = self.make(locked__csv=csv(times, '0.1,0.0'))
        self.assertTrue(self.status(d)[0]['after_end']['flag'])
        d, *_ = self.make()
        r = S.check_run(d, None)
        self.assertFalse(r['complete'])
        self.assertEqual(r['streams']['gt']['status'], 'NO_WINDOW')


def wall_world(x=1.0, name='wall'):
    """x 위치의 얇은 벽(높이 0~1 m, y -1~1)."""
    t = W.box_tris([0.02, 2.0, 1.0]) + np.array([x + 0.01, 0.0, 0.5])
    return {'objects': {name: t}}


class StaticContact(unittest.TestCase):
    def run_to(self, x1, **kw):
        return W.static_contact((straight(0.0, x1, **kw), None), wall_world(), (0.0, 0.0, 0.0))

    def test_box_mesh_is_closed(self):
        t = W.box_tris([2, 4, 6])
        self.assertEqual(len(t), 12)
        area = sum(np.linalg.norm(np.cross(b - a, c - a)) / 2 for a, b, c in t)
        self.assertAlmostEqual(area, 2 * (8 + 12 + 24))

    def test_clear_near_contact(self):
        r = self.run_to(0.6)
        self.assertEqual((r['sim']['status'], r['real']['status']), ('CLEAR', 'CLEAR'))
        r = self.run_to(1.0 - 0.145 - 0.008)
        self.assertEqual((r['sim']['status'], r['real']['status']), ('NEAR', 'CONTACT'))
        self.assertEqual(r['sim']['object'], 'wall')
        r = self.run_to(0.87)
        self.assertEqual(r['sim']['status'], 'CONTACT')

    def test_height_band(self):
        high = {'objects': {'shelf': W.box_tris([0.02, 2.0, 0.1]) + np.array([0.5, 0.0, 0.5])}}
        r = W.static_contact((straight(0.0, 0.8), None), high, (0.0, 0.0, 0.0))
        self.assertEqual((r['sim']['status'], r['real']['status']), ('CLEAR', 'CLEAR'))

    def test_origin_shift(self):
        r = W.static_contact((straight(0.0, 0.87), None), wall_world(11.0), (10.0, 0.0, 0.0))
        self.assertEqual(r['sim']['status'], 'CONTACT')

    def test_bad_data(self):
        rows = straight(0.0, 0.6)
        cut = rows[:50] + rows[150:]
        for gt, origin in (((None, 'NO_FILE'), (0, 0, 0)), ((rows, None), None), ((cut, None), (0, 0, 0)), ((rows[:3], None), (0, 0, 0))):
            r = W.static_contact(gt, wall_world(), origin)
            self.assertEqual({v['status'] for v in r.values()}, {'DATA_INVALID'})


class MapEval(unittest.TestCase):
    segments = np.array([[0, 0, 4, 0], [4, 0, 4, 2.5], [4, 2.5, 0, 3.0], [0, 3.0, 0, 0], [1.5, 1.0, 2.0, 1.4]], float)

    def test_fit_recovers_rotation_and_shift_and_distortion_is_separate(self):
        truth = M.Truth(self.segments)
        cells = truth.points[::25]
        moved = M.transform(cells, math.radians(10), 0.3, -0.2)
        fit = M.best_fit(truth, moved)
        self.assertLess(M.on_wall(truth, moved)['on_wall_fraction'], 0.5)
        self.assertGreater(M.on_wall(truth, M.transform(moved, *fit))['on_wall_fraction'], 0.97)
        self.assertAlmostEqual(math.degrees(fit[0]), -10, delta=0.6)
        double = np.concatenate([cells, M.transform(cells, math.radians(12), 0.5, 0.4)])   # 겹벽: 강체 변환 하나로 못 맞춘다
        f2 = M.best_fit(truth, double)
        self.assertLess(M.on_wall(truth, M.transform(double, *f2))['on_wall_fraction'], 0.8)

    def make_run(self, gate_offset, save_offset, moving=False):
        d = tmp()
        arr = np.array([r[:4] for r in straight(0.0, 3.0, hold=8.0)])
        if moving:
            arr[-400:, 1] += np.linspace(0, 0.2, 400)
        lines = [json.dumps({'t': float(r[0]), 'topic': 'gate', 'data': {'localization': {'ok': True, 'age_s': 0.0,
                 'pose': [float(r[1]) + gate_offset, float(r[2]), 0.0]}}}) for r in arr[::10]]
        (d / 'driver_topics.jsonl').write_text('\n'.join(lines) + '\n')
        (d / 'cli_save').mkdir()
        (d / 'cli_save.log').write_text('SAVE_OK dir=x pose x=0 y=0 yaw=0deg hit=0.85\n')
        f = d / 'cli_save/before.json'
        f.write_text(json.dumps({'tf_pose': [float(arr[-1, 1]) + save_offset, 0.0, 0.0]}))
        os.utime(f, (arr[-1, 0], arr[-1, 0]))
        return d, arr

    def test_save_verdict_against_truth(self):
        d, arr = self.make_run(0.0, 2.04)
        r = M.save_error(d, arr)
        self.assertEqual((r['cli'], r['truth_verdict'], r['status']), ('SAVE_OK', 'EXCEEDS', 'OK'))
        self.assertAlmostEqual(r['pos_err_m'], 2.04, places=3)
        d, arr = self.make_run(0.0, 0.1)
        self.assertEqual(M.save_error(d, arr)['truth_verdict'], 'WITHIN')
        d, arr = self.make_run(0.0, 0.1, moving=True)
        self.assertEqual(M.save_error(d, arr)['status'], 'MOVING_AT_SAVE')

    def test_trajectory_absolute_vs_aligned(self):
        d, arr = self.make_run(0.5, 0.0)
        t = M.trajectory(d, arr, None)
        self.assertAlmostEqual(t['ate_abs_rmse_m'], 0.5, places=2)
        self.assertLess(t['ate_aligned_rmse_m'], 0.01)                # 일정한 이동은 정렬하면 사라진다 → 절대 값을 함께 본다
        self.assertLess(t['rpe_1m_rmse_m'], 0.01)


class WorldFile(unittest.TestCase):
    def test_office_world_loads(self):
        repo = next(p for p in ROOT.parents if (p / 'capstone_ws').is_dir())
        path = repo / 'experiments/office_limo_sim_20261113/office_limo.world'
        if not path.is_file() or not (Path.home() / 'rmf_demos_humble').is_dir():
            self.skipTest('월드 자료 없음')
        w = W.load_world(path, repo)
        self.assertIn('building_L1', w['objects'])
        self.assertEqual(len(w['objects']), 64)
        segs, names = W.band_segments(w, (10.09, -6.98, 0.0), 0.005, 0.251)
        self.assertGreater((names == 'building_L1').sum(), 100)
        at_spawn = G.distances(segs, 0.0, 0.0, 0.0, REAL).min()
        self.assertGreater(at_spawn, 0.05)                            # 시작 자리는 벽·가구에서 떨어져 있다


if __name__ == '__main__':
    unittest.main(verbosity=2)
