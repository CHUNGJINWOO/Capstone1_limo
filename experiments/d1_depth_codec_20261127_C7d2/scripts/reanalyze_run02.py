#!/usr/bin/env python3
"""run02 의 모든 실행 폴더에 d1_analyze2(구간별 분석)를 적용해 metrics2.json 을 *추가*로 쓴다(원자료·metrics.json 불변). 사용: reanalyze_run02.py <행렬 폴더>"""
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from d1_analyze2 import analyze2
R = Path(sys.argv[1]); runs = json.load(open(R / 'runs.json')); n = 0
for r in runs:
    if r['ok']:
        try: analyze2(R / r['dir'], r['depth']); n += 1
        except Exception as e: print('FAIL', r['dir'], repr(e))
print('reanalyzed', n)
