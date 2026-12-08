"""현재 수정본(f9cc: 구 rows() + footprint_separation + contact_judge)의 v2 반례 판정. 사용: python3 -s -B baseline_v2.py"""
import ast, json, math, os, sys
from pathlib import Path
import numpy as np
exec((Path('..')/'recompute.py').read_text().split("claimed = {}")[0].replace('Path(__file__).resolve().parents[2]','Path.cwd().resolve().parents[2]'))
sys.path.insert(0, str(D7/'harness_fix_1201/tests/gazebo'))
import contact_judge as J
rsrc=(D7/'depth_v87/tests/gazebo/driver_gz.py').read_text()
fn=next(n for n in ast.parse(rsrc).body if isinstance(n,ast.FunctionDef) and n.name=='rows')
meta=json.loads(Path('cases_v2/cases.json').read_text())
for k,m in meta.items():
    g={'os':os,'OUT':str(Path('cases_v2')/k)}; exec(ast.get_source_segment(rsrc,fn),g)
    P,bad=read_gt(Path('cases_v2')/k/'gt.csv')
    true=None if len(P)==0 else float(exact(P[:,1:4],0,0).min())
    try: s=ns['footprint_separation'](g['rows']('gt',m['t_box']),0,0); v='PASS' if J.clear_ok(s) else 'FAIL'
    except Exception as e: s,v=None,'EXC '+type(e).__name__
    print('%-26s 기대 %s 현재 %-4s %s | 도구 간격 %s | 유효 표본 실제 간격 %s'%(k,m['expect'],v,'' if v==m['expect'] else '<<', None if s is None else round(s,4), None if true is None else round(true,4)))
