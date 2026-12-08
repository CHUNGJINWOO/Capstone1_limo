"""접촉 판정·드라이버·집계·실행 전 확인의 단위 확인(ROS·Gazebo 없음). 실행: python3 -s -B tests/unit/test_contact_judge.py
임시 파일은 D5_TEST_TMP(없으면 시스템 임시 폴더) 아래에 만들고 지우지 않는다."""
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tests/gazebo'))
sys.path.insert(0, str(ROOT))
import contact_judge as J  # noqa: E402
import verify_harness as V  # noqa: E402

T0 = 1000.0
BOX = (1.0, 0.0)


def tmp():
    return Path(tempfile.mkdtemp(prefix='contact_', dir=os.environ.get('D5_TEST_TMP') or None))


def path_rows(y, x0=0.0, x1=2.0, n=101, dt=0.1):
    """x0→x1을 직선으로 지나가는 참값. 상자 중심 (1, 0), 반폭 0.15, 로봇 반폭 0.115 → 외곽 간격 = y - 0.265."""
    return [[T0 + i * dt, x0 + (x1 - x0) * i / (n - 1), y, 0.0, 0.0, 0.0] for i in range(n)]


def write(rows, tail='', raw=None):
    f = tmp() / 'gt.csv'
    f.write_text(raw if raw is not None else ''.join(','.join(repr(v) for v in r) + '\n' for r in rows) + tail)
    return f


def judge(rows=None, t1=T0 + 10.0, tail='', raw=None):
    return J.evaluate(J.read_gt(write(rows or [], tail, raw)), BOX, 0.15, T0, t1)


class Values(unittest.TestCase):
    def test_status_by_outline_gap(self):
        for y, status in ((0.50, 'CLEAR'), (0.2755, 'CLEAR'), (0.273, 'NEAR'), (0.268, 'CONTACT'), (0.265, 'CONTACT'), (0.20, 'CONTACT'), (1.5, 'NOT_APPROACHED')):
            r = judge(path_rows(y))
            self.assertEqual(r['status'], status, (y, r))
            self.assertEqual(J.check_ok(r), status == 'CLEAR')
        self.assertAlmostEqual(judge(path_rows(0.285))['separation_m'], 0.02, places=3)

    def test_zero_none_nan(self):
        base = {'status': 'CLEAR'}
        for sep, ok in ((0.0, False), (None, False), (float('nan'), False), (float('inf'), False), (0.01, False), (0.02, True)):
            self.assertEqual(J.check_ok(dict(base, separation_m=sep)), ok, sep)
        self.assertFalse(J.check_ok(None))

    def test_rotated_corner_contact(self):
        rows = [[T0 + i * 0.1, 1.0, 0.15 + 0.18, math.radians(51.6), 0.0, 0.0] for i in range(101)]
        self.assertEqual(judge(rows)['status'], 'CONTACT')


class BadData(unittest.TestCase):
    def check_invalid(self, reason, **kw):
        r = judge(**kw)
        self.assertEqual(r['status'], 'DATA_INVALID', r)
        self.assertTrue(r['reason'].startswith(reason), r)
        self.assertFalse(J.check_ok(r))

    def test_broken_and_nonfinite_lines_anywhere(self):
        good = path_rows(0.5)
        text = lambda rows: ''.join(','.join(repr(v) for v in r) + '\n' for r in rows)
        self.check_invalid('BROKEN_LINE', raw=text(good[:50]) + 'garbage,1\n' + text(good[50:]))
        self.check_invalid('SHORT_LINE', raw=text(good) + '1011.0,1.0\n')
        for bad in (float('nan'), float('inf')):
            rows = [list(r) for r in good]
            rows[70][2] = bad                                  # 여유 표본 뒤의 NaN·inf도 잡는다
            self.check_invalid('NOT_FINITE', rows=rows)
        rows = [list(r) for r in good]
        rows[60][0] = T0
        self.check_invalid('TIME_BACKWARD', rows=rows)
        rows = [list(r) for r in good]
        rows[60][2] += 0.3
        self.check_invalid('JUMP', rows=rows)

    def test_missing_gap_short(self):
        good = path_rows(0.5)
        self.check_invalid('GAP', rows=good[:40] + good[55:])
        self.check_invalid('ENDS_EARLY', rows=good[:60])
        self.check_invalid('LATE_START', rows=good[10:])
        self.check_invalid('FEW_SAMPLES', rows=good[:5])
        self.check_invalid('EMPTY', raw='')
        self.assertEqual(J.evaluate(J.read_gt(tmp() / 'none.csv'), BOX, 0.15, T0, T0 + 10)['status'], 'DATA_INVALID')
        g = J.read_gt(write(good))
        for xy, half, t0 in (((float('nan'), 0), 0.15, T0), (BOX, 0.0, T0), (BOX, 0.15, float('inf')), ((), 0.15, T0)):
            self.assertEqual(J.evaluate(g, xy, half, t0, T0 + 10)['status'], 'DATA_INVALID')

    def test_end_time_required(self):
        g = J.read_gt(write(path_rows(0.5)))
        self.assertEqual(J.evaluate(g, BOX, 0.15, T0, None)['reason'], 'NO_END_TIME')
        self.assertEqual(J.evaluate(g, BOX, 0.15, T0, T0)['status'], 'DATA_INVALID')

    def test_contact_between_samples_is_found(self):
        # 표본 자체는 상자에서 떨어져 있고(x 간격 0.09 m, 회전 모서리), 두 표본 사이의 자세에서만 닿는다.
        a, c = [T0, 1.0, 0.338, math.radians(20), 0.0, 0.0], [T0 + 0.4, 1.0, 0.338, math.radians(80), 0.0, 0.0]
        before = [[T0 - 0.0 + 0.01 * i, a[1], a[2], a[3], 0.0, 0.0] for i in range(10)]
        after = [[T0 + 0.4 + 0.01 * i, c[1], c[2], c[3], 0.0, 0.0] for i in range(10)]
        ends = [J.separation(r[1], r[2], r[3], BOX[0], BOX[1], 0.15) for r in (a, c)]
        self.assertTrue(all(v > J.CONTACT_M for v in ends), ends)
        r = judge(before + after, t1=after[-1][0])
        self.assertEqual(r['status'], 'CONTACT', (ends, r))

    def test_unterminated_last_line_only_is_ignored(self):
        self.assertEqual(judge(path_rows(0.5), tail='1010.1,1.2,0.')['status'], 'CLEAR')

    def test_boxes(self):
        clear, contact, away = judge(path_rows(0.5)), judge(path_rows(0.2)), judge(path_rows(1.5))
        self.assertTrue(J.boxes_ok([clear, clear]))
        for items in ([], [contact], [clear, contact], [away], [clear, away], [{}], [None]):
            self.assertFalse(J.boxes_ok(items), items)


class DriverAndGuard(unittest.TestCase):
    def test_driver_source(self):
        s = (ROOT / 'tests/gazebo/automap_driver.py').read_text()
        self.assertIn('clearance is not None and clearance >= TOUCH_LIMIT and contact_judge.check_ok(contact)', s)   # 0.12 조건 유지 + 외곽 추가
        self.assertIn("d.check('driven_path_map_center_distance_not_contact', worst is not None and worst >= TOUCH_LIMIT,", s)
        self.assertNotIn('def footprint_separation', s)
        self.assertEqual((J.CLEAR_MIN_M, J.CONTACT_M, J.ROBOT_HALF), (0.01, 0.005, (0.145, 0.115)))

    def copy_tree(self):
        d = tmp()
        names = [l.split(None, 1)[1].strip() for l in (ROOT / 'HARNESS_SHA256').read_text().splitlines()]
        for n in names:
            (d / n).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(ROOT / n, d / n)
        return d

    def test_guard_accepts_exact_copy_and_blocks_changes(self):
        d = self.copy_tree()
        self.assertEqual(V.problems(d, ROOT / 'HARNESS_SHA256'), [])
        shutil.copy(ROOT / 'before/automap_driver_fix1.py', d / 'tests/gazebo/automap_driver.py')
        found = V.problems(d, ROOT / 'HARNESS_SHA256')
        self.assertTrue(any('해시 다름' in p for p in found) and any('옛 식' in p for p in found), found)
        self.assertTrue(V.problems(tmp(), ROOT / 'HARNESS_SHA256'))

    def test_run_once_calls_guard_first(self):
        s = (ROOT / 'run_once.sh').read_text()
        self.assertIn('verify_harness.py" "$HERE" ||', s)
        self.assertLess(s.index('verify_harness.py" "$HERE"'), s.index('mkdir -p "$LOG"'))


class Aggregate(unittest.TestCase):
    def make_run(self, root, name, rows, boxes=True, plan='obstacle'):
        run = root / 'runs' / name
        run.mkdir(parents=True)
        (root / 'console' / name).mkdir(parents=True)
        (root / 'console' / name / 'pre.txt').write_text('plan=%s explore_s=1\n' % plan)
        (run / 'gt.csv').write_text(''.join(','.join(repr(v) for v in r) + '\n' for r in rows))
        (run / 'automap_gate_log.jsonl').write_text(''.join(json.dumps({'type': 'mapping', 'state': s, 'gate_t_wall': t}) + '\n'
                                                            for s, t in (('RUNNING', T0), ('PAUSE_REQUESTED', T0 + 10.0))))
        if boxes:
            (run / 'obstacle.json').write_text(json.dumps({'boxes': [{'n': 1, 'xy': list(BOX), 't': T0, 'size_m': 0.3,
                                                                      'min_footprint_separation_m': 9.9, 'seconds_until_1m_away': 3.0}]}))

    def test_whole_run_contact_and_separate_no_data(self):
        d = tmp()
        self.make_run(d, 'a1_contact', path_rows(0.2))              # 저장된 창 값(9.9)이 아니라 전체 기록으로 센다
        self.make_run(d, 'a2_away', path_rows(1.5))
        self.make_run(d, 'a3_nodata', path_rows(0.5), boxes=False)
        self.make_run(d, 'a4_gap', path_rows(0.5)[:40] + path_rows(0.5)[60:])
        self.make_run(d, 'a5_clear', path_rows(0.5))
        out = subprocess.run([sys.executable, '-B', str(ROOT / 'aggregate.py'), 'x=a1,a2,a3,a4,a5'], cwd=d, capture_output=True, text=True)
        self.assertEqual(out.returncode, 0, out.stderr)
        self.assertIn('box met  2 contact 1 near 0', out.stdout)
        self.assertIn('away 2/2 | not_approached 1 data_invalid 1 no_data_runs 1', out.stdout)
        self.assertIn('a3_nodata(NO_OBSTACLE_JSON)', out.stdout)


if __name__ == '__main__':
    unittest.main(verbosity=2)
