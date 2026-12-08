#!/usr/bin/env python3
"""[Claude-06] 수정 판정 입력 확인(d7 원본은 읽기만). 사용: python3 -s -B check_judge.py"""
import ast, math, sys
from pathlib import Path
D7 = Path(__file__).resolve().parents[2] / 'd7_c05_stall_restore_cliff_20261130_Q2v7'
GZ = D7 / 'harness_fix_1201/tests/gazebo'
sys.path.insert(0, str(GZ))
import contact_judge as J
src = (GZ / 'automap_driver.py').read_text()
fn = next(n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name == 'footprint_separation')
ns = dict(math=math, HALF_L=0.145, HALF_W=0.115, BOX_HALF=0.15)
exec(ast.get_source_segment(src, fn), ns)
F = ns['footprint_separation']
def call(f, a):
    try: return f(a)
    except Exception as e: return 'EXC ' + type(e).__name__
print('# clear_ok')
for v in (None, float('nan'), 0.0, -0.1, 0.005, 0.01, 0.0101, float('inf'), '0.5', True):
    print(repr(v), '->', call(J.clear_ok, v))
R = lambda v: {'whole_run_min_separation_m': v}
print('# boxes_clear')
for rows in ([], None, [{}], [R(None)], [R(float('nan'))], [R(0.0)], [R(0.01)], [R(0.02), R(0.0)], [R(float('inf'))]):
    print(rows, '->', call(J.boxes_clear, rows))
nan = float('nan')
print('# footprint_separation + 판정 (상자 원점)')
cases = {
    '빈 경로': [], '0.7 m 밖만': [[0, 2.0, 0, 0]], '접촉 표본': [[0, 0.29, 0, 0]],
    '첫 표본 NaN, 다음 접촉': [[0, nan, nan, nan], [1, 0.29, 0, 0]],
    '여유 표본 뒤 NaN(접촉 자료 손실)': [[0, 0.5, 0, 0], [1, nan, nan, nan]],
    '여유 1표본 뒤 기록 끊김': [[0, 0.5, 0, 0]],
    'NaN만': [[0, nan, nan, nan]],
    '여유 표본 둘 사이 통과(보간 없음)': [[0, -0.35, 0.0, 0], [1, 0.35, 0.0, 0]],
}
for k, p in cases.items():
    s = call(lambda q: F(q, 0.0, 0.0), p)
    print(k, '| 간격', s, '| 판정', call(J.clear_ok, s))
print('# 3자리 반올림(전체 주행)', 0.01049, '->', J.clear_ok(round(0.01049, 3)), '/ 원값', J.clear_ok(0.01049))
print('# 드라이버의 접촉 관련 check 줄')
for i, l in enumerate(src.splitlines(), 1):
    if "d.check('" in l and any(w in l for w in ('touch', 'clear_whole', 'footprint_clear', 'path_clear')):
        print(i, l.strip()[:150])
