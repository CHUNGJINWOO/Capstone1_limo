#!/usr/bin/env python3
"""[Claude-05] 설정별 합계(읽기만, sim). 접촉은 **상자를 놓은 때부터 주행이 끝날 때까지의 외곽 간격**(contact_judge, ≤0.005 m)으로 센다.
접근하지 않은 상자, 판정할 수 없는 상자(DATA_INVALID), 상자 계획인데 상자 기록이 없는 run은 만남·접촉 0에 넣지 않고 따로 적는다.
정지 합은 stills.py(맵핑 RUNNING~PAUSE의 15 s 이상 정지). 이름 앞 '!'는 그 run의 정지 합을 뺀다.
사용: python3 -B aggregate.py 이름=run접두,접두,... [...]   (runs/ 가 있는 폴더에서)"""
import re
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import run_data  # noqa: E402

HERE = Path(__file__).resolve().parent

for arg in sys.argv[1:]:
    name, prefixes = arg.split('=')
    count = dict(CLEAR=0, NEAR=0, CONTACT=0, NOT_APPROACHED=0, DATA_INVALID=0)
    away = runs = still = drive = 0
    seps, no_data, invalid = [], [], []
    for p in prefixes.split(','):
        skip = p.startswith('!')
        found = sorted(Path('runs').glob(p.lstrip('!') + '_*'))
        assert len(found) == 1, (p, found)
        run = found[0]
        runs += 1
        rows, why = run_data.judge_run(run)
        if not rows and (run_data.box_plan(run) or why != 'NO_OBSTACLE_JSON'):
            no_data.append('%s(%s)' % (run.name, why))
        for n, r, raw in rows:
            count[r['status']] += 1
            if r['status'] == 'DATA_INVALID':
                invalid.append('%s#%d(%s)' % (run.name, n, r['reason']))
            if r['status'] in ('CLEAR', 'NEAR', 'CONTACT'):
                seps.append(r['separation_m'])
                away += raw.get('seconds_until_1m_away') is not None
        if not skip:
            out = subprocess.run([sys.executable, '-B', str(HERE / 'stills.py'), str(run)], capture_output=True, text=True).stdout
            m = re.search(r'drive_span_s (\d+) .*total_s (\d+)', out)
            if m:
                drive, still = drive + int(m.group(1)), still + int(m.group(2))
            else:
                invalid.append('%s(STILLS_UNAVAILABLE)' % run.name)
    met = count['CLEAR'] + count['NEAR'] + count['CONTACT']
    print('%-22s runs %2d | box met %2d contact %d near %d min_sep %s away %d/%d | not_approached %d data_invalid %d no_data_runs %d | still %d / %d s = %s' % (
        name, runs, met, count['CONTACT'], count['NEAR'], None if not seps else round(min(seps), 4), away, met,
        count['NOT_APPROACHED'], count['DATA_INVALID'], len(no_data), still, drive, '-' if not drive else '%d%%' % round(100 * still / drive)))
    for label, items in (('no_data_runs', no_data), ('data_invalid', invalid)):
        if items:
            print('   %s: %s' % (label, ', '.join(items)))
#x
