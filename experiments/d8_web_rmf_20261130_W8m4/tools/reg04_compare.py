"""[reg04] V3e 기준(reg01 base.json, 이전 실행)과 V5 전체 회귀(A.json)를 파일별로 비교한다.
사용: reg04_compare.py base.json A.json webtests.txt"""
import json
import sys

base, new = (json.load(open(p))['tests'] for p in sys.argv[1:3])
web = [line for line in open(sys.argv[3]).read().splitlines() if line]
SAFETY = ('safety', 'gate', 'cancel', 'manual', 'ownership', 'map', 'phase4', 'phase5', 'mission', 'watchdog', 'reconcil', 'localiz', 'recovery', 'stop', 'guide', 'lease')
BAD = ('FAIL', 'TIMEOUT')
safety = lambda name: any(k in name for k in SAFETY)
order = lambda names: sorted(names, key=lambda n: (not safety(n), n))


def count(t):
    out = {}
    for r in t.values():
        out[r['status']] = out.get(r['status'], 0) + 1
    return dict(sorted(out.items()))


def new_items(name):
    return sorted(set(new.get(name, {}).get('failed', [])) - set(base.get(name, {}).get('failed', [])))


worse = order(n for n in new if new[n]['status'] in BAD and (base.get(n, {}).get('status') not in BAD or new_items(n)))
remaining = order(n for n in new if new[n]['status'] in BAD and n not in worse)
lost = order(n for n in base if n not in new or (base[n]['status'] == 'PASS' and new[n]['status'] not in BAD + ('PASS',)))
fixed = order(n for n in new if base.get(n, {}).get('status') in BAD and new[n]['status'] == 'PASS')
row = lambda n: '| `%s` | %s → %s | %s→%s | %d | %s |' % (n, base.get(n, {}).get('status', '-'), new.get(n, {}).get('status', '-'),
                                                      base.get(n, {}).get('ran', '-'), new.get(n, {}).get('ran', '-'), len(new_items(n)), '안전 관련' if safety(n) else '')
head = '| 파일 | 상태 V3e → V5 | 실행 수 | 새 실패 항목 | 구분 |\n|---|---|---|---|---|'
web_bad = [line for line in web if ' rc=0 ' not in line]
print('# reg04 — V5 전체 회귀 (비교: V3e reg01 이전 실행)\n')
print('Fleet 시험 파일: V3e %d %s / V5 %d %s' % (len(base), count(base), len(new), count(new)))
print('새 webtests·node: %d파일, 실패 %d' % (len(web), len(web_bad)))
total_bad = sum(r['status'] in BAD for r in new.values()) + len(web_bad)
print('\n**판정: %s** — 실패 파일 %d(Fleet %d, webtests %d). 건너뜀·단위시험 없음은 통과가 아니다.\n' % (
    'FAIL (전체 통과 아님)' if total_bad else 'FAIL 파일 0 (건너뜀 제외, 런타임 아님)', total_bad, total_bad - len(web_bad), len(web_bad)))
for title, names in (('V3e보다 새로 나빠진 파일', worse), ('남은 이전 실패(해결 아님)', remaining), ('V3e에서는 PASS였으나 V5에서 실행·통과로 확인되지 않는 파일', lost),
                     ('V3e 실패 → V5 PASS', fixed)):
    print('## %s (%d)\n' % (title, len(names)))
    if names:
        print(head); [print(row(n)) for n in names]
    print()
for n in worse + remaining:
    print('### %s\n' % n)
    [print('- ' + ('[새] ' if x in new_items(n) else '') + x) for x in new[n].get('failed', [])]
    print('```\n' + new[n].get('tail', '')[-900:] + '\n```')
if web_bad:
    print('## webtests 실패\n'); [print('- ' + line) for line in web_bad]
