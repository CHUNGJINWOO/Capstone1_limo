#!/usr/bin/env python3
"""기존 단위 시험 두 개를 r4 후보(analyze.py)로 실행. 사용: python3 -s -B tools/run_tests_r4.py <시험 파일>"""
import importlib.util, runpy, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain')); sys.path.insert(1, str(ROOT / 'tools'))
spec = importlib.util.spec_from_file_location('analyze', ROOT / 'terrain_r4_cand' / 'analyze.py')
m = importlib.util.module_from_spec(spec); sys.modules['analyze'] = m; spec.loader.exec_module(m)
assert m.Params().surf_below_points is True
sys.argv = [sys.argv[1]]
try:
    runpy.run_path(str(ROOT / 'tools' / Path(sys.argv[0]).name), run_name='__main__')
finally:
    print('analyze 사용 파일:', sys.modules['analyze'].__file__)
