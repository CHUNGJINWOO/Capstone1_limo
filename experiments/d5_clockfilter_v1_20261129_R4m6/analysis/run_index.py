"""runs/ 전체 색인: 각 실행의 판정 합계와 무효·주석 표시. 사용: run_index.py <runs> > run_index.md"""
import glob
import json
import os
import sys

root = sys.argv[1]
print('| run | 판정(PASS/FAIL) | LEAK_CHECK | 표시 |')
print('|---|---|---|---|')
for d in sorted(p for p in glob.glob(root + '/*') if os.path.isdir(p)):
    tally = []
    for f in sorted(glob.glob(d + '/result*.json')):
        try:
            s = json.load(open(f)).get('summary', {})
            tally.append('%d/%d' % (s.get('PASS', 0), s.get('FAIL', 0)))
        except (OSError, ValueError, AttributeError):
            tally.append('판독 불가')
    leak = ''
    if os.path.exists(d + '/runner.log'):
        for line in open(d + '/runner.log', errors='replace'):
            if line.startswith('LEAK_CHECK'):
                leak = line.split()[0].split('=')[1]
    mark = '무효' if os.path.exists(d + '/INVALID.txt') else ('주석' if os.path.exists(d + '/NOTE.txt') else '')
    print('| %s | %s | %s | %s |' % (os.path.basename(d), ', '.join(tally) or '–', leak or '–', mark))
