#!/usr/bin/env python3
"""[Claude-05 12-02] Depth 필터와 시험 판정 도구의 NaN·inf·누락 감사(Hypothesis 6.36, ROS 없음, 대상 코드는 읽기만).

규칙: settings(database=None), 시드 고정. 속성마다 **먼저 고의 결함판**에 돌려 반례가 나오는지 확인(검출 못 하면 속성이 약함),
그다음 실제 코드에 돌린다. 결과(대조 검출 여부, 실제 코드의 최소 반례)를 JSON으로 낸다.
사용: python3 -s -B nan_audit.py <시험 폴더(viscol_gz 사본)> <새 결과.json>"""
import ast
import json
import math
import os
import sys
import tempfile
import types
from pathlib import Path

import numpy as np
from hypothesis import HealthCheck, given, seed, settings
from hypothesis import strategies as st

RUN = Path(sys.argv[1]).resolve()
REPO = next(p for p in RUN.parents if (p / 'capstone_ws').is_dir())
sys.path.insert(0, str(RUN))
sys.path.insert(0, str(RUN / 'tests/gazebo'))
sys.path.insert(0, str(REPO / 'capstone_ws/src/limo_depth_obstacles'))
import contact_judge as J  # noqa: E402
import map_eval as M  # noqa: E402
import stream_check as S  # noqa: E402
import tilt_check as T  # noqa: E402
from limo_depth_obstacles import filtering as F  # noqa: E402

CFG = settings(database=None, max_examples=300, deadline=None, suppress_health_check=[HealthCheck.too_slow])
SEED = 20261202
TMP = Path(tempfile.mkdtemp(prefix='nan_audit_', dir=os.environ.get('D5_TEST_TMP') or None))
anyf = st.floats(allow_nan=True, allow_infinity=True, width=32)
finite = st.floats(min_value=-5, max_value=5, allow_nan=False, width=32)
bad = st.sampled_from([float('nan'), float('inf'), float('-inf')])


def attempt(prop, *strategies):
    """속성 함수(prop은 위반 시 AssertionError)를 돌려 (통과 여부, 최소 반례)를 돌려준다."""
    last = {}

    def body(args):
        try:
            prop(*args)
        except AssertionError as exc:
            last['args'], last['why'] = args, str(exc)[:300]
            raise

    test = seed(SEED)(CFG(given(st.tuples(*strategies))(body)))
    try:
        test()
        return True, None
    except AssertionError:
        return False, {'args': repr(last.get('args'))[:400], 'why': last.get('why')}


results = {}


def audit(name, make_prop, real, mutant, strategies):
    detected, example = attempt(make_prop(mutant), *strategies)
    ok, found = attempt(make_prop(real), *strategies)
    results[name] = {'control_detected': not detected, 'real_ok': ok, 'counterexample': found}


# ---------------------------------------------------------------- 1) Depth 필터
IDENTITY = types.SimpleNamespace(translation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                                 rotation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
points = st.lists(st.tuples(anyf, anyf, anyf), min_size=1, max_size=20)


def prop_filter_outputs(fn):
    def p(pts):
        marked, clear, counts = fn(np.array(pts, np.float32), IDENTITY, 0.2, 2.5, 0.025, 0.35, 0.19)
        assert np.isfinite(clear).all() and np.isfinite(marked).all(), '비유한 점이 출력됨'
        d = np.linalg.norm(clear, axis=1)
        assert ((d >= 0.2 - 1e-6) & (d <= 2.5 + 1e-6)).all(), '거리 범위 밖'
        assert ((marked[:, 2] >= 0.025 - 1e-6) & (marked[:, 2] <= 0.35 + 1e-6) & (np.hypot(marked[:, 0], marked[:, 1]) > 0.19 - 1e-6)).all()
        assert counts['obstacle_points'] == len(marked) and counts['valid_points'] == len(clear)
    return p


def mutant_filter(points_, transform, lo, hi, zlo, zhi, r):
    a = np.asarray(points_, np.float32).reshape(-1, 3)
    d = np.linalg.norm(a, axis=1)
    clear = a[~(d < lo) & ~(d > hi)]                          # NaN이 통과하는 거꾸로 쓴 범위 검사
    mask = (clear[:, 2] >= zlo) & (clear[:, 2] <= zhi) & (np.hypot(clear[:, 0], clear[:, 1]) > r)
    return clear[mask], clear, {'obstacle_points': int(mask.sum()), 'valid_points': len(clear)}


audit('depth_filter_output_finite_and_bounded', prop_filter_outputs, F.filter_points, mutant_filter, (points,))


def prop_bad_params(fn):
    """설정값이 비유한이면 '표시는 안 하면서 지우기만 하는' 결과를 내면 안 된다(예외를 내거나 지우기도 비워야 한다)."""
    def p(which, value):
        args = [0.2, 2.5, 0.025, 0.35, 0.19]
        args[which] = value
        pts = np.array([[1.0, 0.0, 0.1], [0.8, 0.3, 0.05]], np.float32)          # 두 점 모두 정상 설정에서 장애물
        try:
            marked, clear, _ = fn(pts, IDENTITY, *args)
        except ValueError:
            return
        assert not (len(clear) > 0 and len(marked) < len(clear)), '비유한 설정 %d=%r: 지우기 %d점, 표시 %d점' % (which, value, len(clear), len(marked))
    return p


def checked_filter(pts, tf, *args):
    if not all(math.isfinite(a) for a in args):
        raise ValueError('params')
    return F.filter_points(pts, tf, *args)


audit('depth_filter_bad_parameter_never_clears_only', prop_bad_params, F.filter_points, F.filter_points if False else
      (lambda pts, tf, *a: F.filter_points(pts, tf, a[0], a[1], float('nan'), a[3], a[4])), (st.integers(0, 4), bad))
results['depth_filter_bad_parameter_never_clears_only']['note'] = '대조: 최소 높이를 NaN으로 고정한 결함판'


def prop_stamp_age(fn):
    def p(now, stamp):
        a = fn(now, stamp)
        assert not (-0.2 <= a <= 0.38) or (math.isfinite(now) and math.isfinite(stamp)), '비유한 시각이 신선으로 판정'
    return p


audit('depth_stamp_age_nonfinite_not_fresh', prop_stamp_age, F.stamp_age, lambda n, s: 0.0 if n != n or s != s else n - s,
      (anyf, anyf))


# ---------------------------------------------------------------- 2) 시험 드라이버의 정지 판정(driver_gz.rows / nonzero / travelled)
def driver_functions(source):
    tree = ast.parse(source)
    ns = {'os': os, 'math': math}
    wanted = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'rows']
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'G')
    wanted += [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in ('nonzero', 'travelled')]
    exec(compile(ast.Module(body=wanted, type_ignores=[]), 'driver_gz', 'exec'), ns)
    return ns


DRIVER = driver_functions((RUN / 'tests/gazebo/driver_gz.py').read_text())


def stationary(ns, folder):
    """드라이버의 '정지' 점검식 그대로: not nonzero(since) and travelled(since) < 0.02."""
    ns['OUT'] = str(folder)
    return not ns['nonzero'](None, since=100.0) and ns['travelled'](None, 100.0) < 0.02


def strict_stationary(_ns, folder):
    """대조용 정상판: 기록이 있고 모든 값이 유한해야 정지로 본다."""
    try:
        out = []
        for name in ('locked', 'gt'):
            r = [[float(v) for v in l.split(',')] for l in (Path(folder) / (name + '.csv')).read_text().split('\n') if l]
            r = [q for q in r if not q[0] < 100.0]
            if len(r) < 5 or not all(math.isfinite(v) for q in r for v in q):
                return False
            out.append(r)
        return all(abs(q[1]) <= 1e-4 and abs(q[2]) <= 1e-4 for q in out[0]) and \
            sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(out[1], out[1][1:])) < 0.02
    except (OSError, ValueError, IndexError):
        return False


defect = st.sampled_from(['locked_missing', 'gt_missing', 'both_missing', 'locked_empty', 'locked_nan', 'gt_nan', 'gt_garbage_then_motion',
                          'locked_garbage_then_motion', 'locked_stops_early'])


def prop_stationary(check):
    def p(kind, k):
        d = Path(tempfile.mkdtemp(dir=TMP))
        locked = ['%.2f,0.0,0.0' % (100 + 0.1 * i) for i in range(30)]
        gt = ['%.2f,0.0,0.0,0.0' % (100 + 0.1 * i) for i in range(30)]
        if kind == 'locked_nan':
            locked[k] = '%.2f,nan,nan' % (100 + 0.1 * k)
        if kind == 'gt_nan':
            gt[k] = '%.2f,nan,nan,0.0' % (100 + 0.1 * k)
        if kind == 'gt_garbage_then_motion':
            gt = gt[:k] + ['xx'] + ['%.2f,%.2f,0.0,0.0' % (104 + 0.1 * i, 0.1 * i) for i in range(10)]
        if kind == 'locked_garbage_then_motion':
            locked = locked[:k] + ['xx'] + ['%.2f,0.14,0.0' % (104 + 0.1 * i) for i in range(10)]
        if kind == 'locked_stops_early':
            locked = ['99.00,0.0,0.0']
        if kind not in ('locked_missing', 'both_missing'):
            (d / 'locked.csv').write_text('' if kind == 'locked_empty' else '\n'.join(locked) + '\n')
        if kind not in ('gt_missing', 'both_missing'):
            (d / 'gt.csv').write_text('\n'.join(gt) + '\n')
        assert not check(DRIVER, d), '결함 기록(%s)에서 정지 점검 통과' % kind
    return p


audit('driver_stationary_check_never_passes_on_bad_records', prop_stationary, stationary, strict_stationary, (defect, st.integers(0, 29)))
# 이 속성은 '결함판이 반례를 내야' 의미가 있으므로 대조를 반대로 둔다: 정상판(strict)은 통과해야 한다.
ok_strict, _ = attempt(prop_stationary(strict_stationary), defect, st.integers(0, 29))
ok_real, ex = attempt(prop_stationary(stationary), defect, st.integers(0, 29))
results['driver_stationary_check_never_passes_on_bad_records'] = {'control_strict_version_passes': ok_strict, 'real_ok': ok_real,
                                                                  'counterexample': ex}
per_kind = {}
for kind in ['locked_missing', 'gt_missing', 'both_missing', 'locked_empty', 'locked_nan', 'gt_nan', 'gt_garbage_then_motion',
             'locked_garbage_then_motion', 'locked_stops_early']:
    try:
        prop_stationary(stationary)(kind, 10)
        per_kind[kind] = 'rejected'
    except AssertionError:
        per_kind[kind] = 'PASSED_STATIONARY'
results['driver_stationary_check_never_passes_on_bad_records']['per_defect'] = per_kind


# ---------------------------------------------------------------- 3) 기록 누락 도구: 끝 뒤의 움직임
def prop_after_end(fn):
    def p(where, k):
        d = Path(tempfile.mkdtemp(dir=TMP))
        gt = ['%.2f,0.0,0.0' % (100 + 0.1 * i) for i in range(100)]
        locked = ['%.2f,0.0,0.0' % (100 + 0.1 * i) for i in range(100)]
        if where == 'gt':
            gt[60 + k] = '%.2f,nan,nan' % (100 + 0.1 * (60 + k))
        else:
            locked[60 + k] = '%.2f,nan,nan' % (100 + 0.1 * (60 + k))
        (d / 'gt.csv').write_text('\n'.join(gt) + '\n')
        (d / 'locked.csv').write_text('\n'.join(locked) + '\n')
        r = fn(d, 105.0, {})
        assert r is None or r['flag'], '끝 뒤 %s의 NaN이 정상(움직임 없음)으로 판정: %r' % (where, r)
    return p


def strict_after_end(d, t1, cache):
    r = S.motion_after_end(d, t1, cache)
    if r is None:
        return None
    vals = [float(v) for n in ('gt', 'locked') for l in (d / (n + '.csv')).read_text().split() for v in l.split(',')]
    return None if not all(math.isfinite(v) for v in vals) else r


ok_c, _ = attempt(prop_after_end(strict_after_end), st.sampled_from(['gt', 'locked']), st.integers(0, 39))
ok_r, ex = attempt(prop_after_end(S.motion_after_end), st.sampled_from(['gt', 'locked']), st.integers(0, 39))
results['stream_check_motion_after_end_nan'] = {'control_strict_version_passes': ok_c, 'real_ok': ok_r, 'counterexample': ex}


# ---------------------------------------------------------------- 4) 접촉·기울기·저장 판정
def prop_judge_nan(evaluate_ok):
    def p(col, k, value):
        rows = [[100 + 0.02 * i, 0.002 * i, 0.5, 0.0, 0.0, 0.0] for i in range(400)]
        rows[k][col] = value
        d = Path(tempfile.mkdtemp(dir=TMP)) / 'gt.csv'
        d.write_text(''.join(','.join(repr(v) for v in r) + '\n' for r in rows))
        assert not evaluate_ok(d), '비유한 참값에서 접촉 점검 통과(열 %d=%r)' % (col, value)
    return p


def judge_ok(path):
    return J.check_ok(J.evaluate(J.read_gt(path), (1.0, 0.0), 0.15, 100.0, 100 + 0.02 * 399))


def judge_ok_mutant(path):
    rows = [[float(v) for v in l.split(',')] for l in path.read_text().split()]
    r = J.evaluate(([q for q in rows if all(math.isfinite(v) for v in q)], None), (1.0, 0.0), 0.15, 100.0, 100 + 0.02 * 399)
    return J.check_ok(r)                                     # 비유한 줄을 조용히 버리는 결함판


audit('contact_judge_nonfinite_never_pass', prop_judge_nan, judge_ok, judge_ok_mutant, (st.integers(0, 3), st.integers(5, 390), bad))


def prop_save(fn):
    def p(i, value):
        d = Path(tempfile.mkdtemp(dir=TMP))
        (d / 'cli_save').mkdir()
        pose = [0.0, 0.0, 0.0]
        pose[i] = value
        (d / 'cli_save/before.json').write_text(json.dumps({'tf_pose': pose}))
        os.utime(d / 'cli_save/before.json', (110.0, 110.0))
        arr = np.array([[100 + 0.1 * k, 0.0, 0.0, 0.0] for k in range(120)])
        try:
            r = fn(d, arr)
        except ValueError:
            return
        assert r.get('truth_verdict') != 'WITHIN', '비유한 저장 자세가 WITHIN'
    return p


audit('map_eval_nonfinite_save_pose_not_within', prop_save, M.save_error,
      lambda d, arr: {'truth_verdict': 'WITHIN'} if True else None, (st.integers(0, 2), bad))


def prop_tilt(fn):
    def p(col, k, value):
        d = Path(tempfile.mkdtemp(dir=TMP))
        rows = [[100 + 0.02 * i, 10.0, -7.0, 0.045, 0.0, 0.0, 0.0, 1.0] for i in range(300)]
        rows[k][col] = value
        (d / 'gt3d.csv').write_text(''.join(','.join(repr(v) for v in r) + '\n' for r in rows))
        (d / 'gt.csv').write_text(''.join('%r,0,0,0,0,0\n' % r[0] for r in rows if math.isfinite(r[0])))
        assert fn(d)['status'] != 'CLEAR', '비유한 기록이 CLEAR'
    return p


audit('tilt_check_nonfinite_not_clear', prop_tilt, T.check, lambda d: {'status': 'CLEAR'},
      (st.integers(0, 7), st.integers(100, 299), bad))

Path(sys.argv[2]).write_text(json.dumps({'run_folder': str(RUN), 'hypothesis_seed': SEED, 'max_examples': 300, 'results': results},
                                        ensure_ascii=False, indent=1))
for k, v in results.items():
    print(k, {x: y for x, y in v.items() if x not in ('counterexample', 'per_defect')})
    if v.get('counterexample'):
        print('    반례:', v['counterexample']['why'])
    if 'per_defect' in v:
        print('    결함별:', v['per_defect'])
