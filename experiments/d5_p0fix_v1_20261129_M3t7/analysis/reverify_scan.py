"""기존 격리망 실행의 env.txt에서 꺼져 있던 안전 설정을 모아 재검증 대상을 표시한다(읽기 전용, 기존 폴더 무수정)."""
import collections
import glob
import json
import os
import re
from pathlib import Path

EXP = Path(__file__).resolve().parents[2]
rows = []
for env in sorted(glob.glob(str(EXP / 'd5_*/runs/*/env.txt'))):
    run = Path(env).parent
    s = open(env, errors='replace').read()
    get = lambda k: (re.search(r'\b%s=(\S*)' % k, s) or [None, None])[1]
    res = None
    try:
        res = json.load(open(run / 'result.json'))['summary']
    except Exception:
        pass
    rows.append({'folder': run.parts[-3].split('_2026')[0], 'run': run.name, 'scen': get('scen'), 'wd': get('watchdog_chain'),
                 'sec': get('security'), 'clock': get('clock_sync'), 'unlatch_off': get('safety_no_unlatch'),
                 'pass': bool(res) and not res.get('FAIL') and res.get('PASS', 0) > 0, 'result': res})
out = Path(__file__).with_name('reverify_runs.tsv')
with open(out, 'w') as f:
    f.write('folder\trun\tscenario\twatchdog_chain\tsecurity\tclock_sync\tall_checks_pass\tflags\n')
    for r in rows:
        flags = []
        if r['wd'] != '1':
            flags.append('WATCHDOG_CHAIN_OFF')
        if r['wd'] == '1':
            flags.append('RESET_PEER_CHECK_OFF')
        if r['sec'] != '1':
            flags.append('SECURITY_OFF')
        if r['clock'] != '1':
            flags.append('CLOCK_EVIDENCE_OFF')
        if r['unlatch_off'] == '1':
            flags.append('UNLATCH_OFF_INTENTIONAL')
        f.write('\t'.join(str(x) for x in (r['folder'], r['run'], r['scen'], r['wd'], r['sec'], r['clock'], r['pass'], ','.join(flags))) + '\n')
print('runs', len(rows))
for key, cond in (('watchdog chain off', lambda r: r['wd'] != '1'), ('watchdog chain on (reset peer check off)', lambda r: r['wd'] == '1'),
                  ('security off', lambda r: r['sec'] != '1'), ('clock evidence off', lambda r: r['clock'] != '1')):
    sel = [r for r in rows if cond(r)]
    c = collections.Counter((r['folder'], r['scen']) for r in sel if r['pass'])
    print('\n== %s: runs=%d all-pass=%d' % (key, len(sel), sum(c.values())))
    if 'peer' not in key:
        by = collections.defaultdict(collections.Counter)
        for (fo, sc), n in c.items():
            by[sc][fo] += n
        for sc in sorted(by, key=str):
            print('   %-24s %s' % (sc, dict(by[sc])))
