#!/usr/bin/env python3
"""[Claude-05 12-02] 정지 점검(driver_gz.rows/nonzero/travelled) 속성 시험: 결함 기록은 불통과, 정상 정지는 통과, 실제 움직임은 불통과.
Hypothesis(database=None, 시드 고정). 사용: python3 -s -B test_stationary.py <driver_gz.py> [...]  → 파일마다 결과 JSON, 모두 통과면 0."""
import ast
import json
import math
import os
import sys
import tempfile
from pathlib import Path

from hypothesis import given, seed, settings
from hypothesis import strategies as st

DEFECTS = ['locked_missing', 'gt_missing', 'both_missing', 'locked_empty', 'locked_nan', 'gt_nan', 'gt_garbage_then_motion',
           'locked_garbage_then_motion', 'locked_stops_early', 'locked_inf', 'gt_nan_time']
TMP = Path(tempfile.mkdtemp(prefix='still_', dir=os.environ.get('D5_TEST_TMP') or None))


def load(path):
    tree = ast.parse(Path(path).read_text())
    ns = {'os': os, 'math': math}
    body = [n for n in tree.body if (isinstance(n, ast.FunctionDef) and n.name in ('rows', 'evidence'))
            or (isinstance(n, ast.Assign) and any(getattr(t, 'id', '') == 'MIN_STILL_ROWS' for t in n.targets))]
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'G')
    body += [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in ('nonzero', 'travelled')]
    exec(compile(ast.Module(body=body, type_ignores=[]), str(path), 'exec'), ns)
    return ns


def write(kind, k, vx=0.0, step=0.0, tail=''):
    d = Path(tempfile.mkdtemp(dir=TMP))
    locked = ['%.2f,%.3f,0.0' % (100 + 0.1 * i, vx) for i in range(30)]
    gt = ['%.2f,%.4f,0.0,0.0' % (100 + 0.1 * i, step * i) for i in range(30)]
    if kind in ('locked_nan', 'locked_inf'):
        locked[k] = '%.2f,%s,0.0' % (100 + 0.1 * k, 'nan' if kind == 'locked_nan' else 'inf')
    if kind == 'gt_nan':
        gt[k] = '%.2f,nan,nan,0.0' % (100 + 0.1 * k)
    if kind == 'gt_nan_time':
        gt[k] = 'nan,0.0,0.0,0.0'
    if kind == 'gt_garbage_then_motion':
        gt = gt[:k] + ['xx'] + ['%.2f,%.2f,0.0,0.0' % (104 + 0.1 * i, 0.1 * i) for i in range(10)]
    if kind == 'locked_garbage_then_motion':
        locked = locked[:k] + ['xx'] + ['%.2f,0.14,0.0' % (104 + 0.1 * i) for i in range(10)]
    if kind == 'locked_stops_early':
        locked = ['99.00,0.0,0.0']
    if kind not in ('locked_missing', 'both_missing'):
        (d / 'locked.csv').write_text('' if kind == 'locked_empty' else '\n'.join(locked) + '\n' + tail)
    if kind not in ('gt_missing', 'both_missing'):
        (d / 'gt.csv').write_text('\n'.join(gt) + '\n' + tail)
    return d


def stationary(ns, d):
    """점검식 그대로. 예외가 나면 'CRASH'(통과도 판정도 아님)."""
    ns['OUT'] = str(d)
    try:
        return bool(not ns['nonzero'](None, since=100.0) and ns['travelled'](None, 100.0) < 0.02)
    except Exception:
        return 'CRASH'


def run(path):
    ns = load(path)
    out = {}
    for kind in DEFECTS:
        bad, crashed = [], []

        @seed(20261202)
        @settings(database=None, max_examples=40, deadline=None)
        @given(k=st.integers(0, 29))
        def p(k):
            got = stationary(ns, write(kind, k))
            if got == 'CRASH':
                crashed.append(k)
            elif got:
                bad.append(k)
                raise AssertionError(kind)
        try:
            p()
            out[kind] = 'rejected' + ('(예외 %d회)' % len(crashed) if crashed else '')
        except AssertionError:
            out[kind] = 'PASSED_STATIONARY(k=%d)' % bad[-1]
    for name, kw, want in (('good_stationary', {}, True), ('good_with_unterminated_tail', {'tail': '103.1,0.'}, True),
                           ('moving_command', {'vx': 0.14}, False), ('moving_ground_truth', {'step': 0.01}, False)):
        got = stationary(ns, write('none', 0, **kw))
        out[name] = 'ok' if got is want else 'WRONG(%s)' % got
    return out


if __name__ == '__main__':
    failed = 0
    for f in sys.argv[1:]:
        r = run(f)
        failed += sum(1 for v in r.values() if v not in ('rejected', 'ok'))
        print(f, json.dumps(r, ensure_ascii=False))
    sys.exit(1 if failed else 0)
