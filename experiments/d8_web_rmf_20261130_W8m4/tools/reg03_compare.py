"""[reg03] reg01의 V3e 기준과 V4(A), T1 적용(B)을 파일별로 비교한다. 사용: reg03_compare.py base.json A.json B_T1.json"""
import json
import sys

base, a, b = (json.load(open(p))['tests'] for p in sys.argv[1:4])
SAFETY = ('safety', 'gate', 'cancel', 'manual', 'ownership', 'map', 'phase4', 'phase5', 'mission', 'watchdog', 'reconcil', 'localiz')


def line(name):
    o, n = base.get(name, {}), a.get(name, {})
    new = sorted(set(n.get('failed', [])) - set(o.get('failed', [])))
    gone = sorted(set(o.get('failed', [])) - set(n.get('failed', [])))
    return '| `%s` | %s → %s | %s→%s | %d | %d | %s |' % (name, o.get('status', '-'), n.get('status', '-'), o.get('ran', '-'), n.get('ran', '-'),
                                                   len(new), len(gone), '안전 관련' if any(k in name for k in SAFETY) else '')


def count(t):
    out = {}
    for r in t.values():
        out[r['status']] = out.get(r['status'], 0) + 1
    return dict(sorted(out.items()))


changed = sorted(n for n in set(base) | set(a) if (base.get(n, {}).get('status'), base.get(n, {}).get('ran'), base.get(n, {}).get('failed'))
                 != (a.get(n, {}).get('status'), a.get(n, {}).get('ran'), a.get(n, {}).get('failed')))
newbad = [n for n in changed if a.get(n, {}).get('status') in ('FAIL', 'TIMEOUT') and
          (base.get(n, {}).get('status') not in ('FAIL', 'TIMEOUT') or set(a[n].get('failed', [])) - set(base[n].get('failed', [])))]
common = sorted(n for n in a if a[n]['status'] in ('FAIL', 'TIMEOUT') and base.get(n, {}).get('status') in ('FAIL', 'TIMEOUT'))
head = '| 파일 | 상태 V3e → V4 | 실행 수 | 새 실패 항목 | 없어진 실패 항목 | 구분 |\n|---|---|---|---|---|---|'
print('# reg03 비교 (V3e reg01 기준 → V4 복사본, T1 미적용)\n')
print('파일 수: V3e %d %s / V4 %d %s\n' % (len(base), count(base), len(a), count(a)))
print('## V4에서 새로 나빠진 파일 (%d)\n' % len(newbad)); print(head); [print(line(n)) for n in newbad]
for n in newbad:
    print('\n### %s\n' % n); [print('- ' + x) for x in sorted(set(a[n].get('failed', [])) - set(base.get(n, {}).get('failed', [])))]
    print('```\n' + a[n].get('tail', '')[-900:] + '\n```')
print('\n## 그 밖에 달라진 파일 (%d)\n' % len(set(changed) - set(newbad))); print(head); [print(line(n)) for n in changed if n not in newbad]
print('\n## 양쪽 모두 실패(해결 아님, %d)\n' % len(common)); print(head); [print(line(n)) for n in common]
print('\n## T1(시험 계정만 변경) 적용 전후 — 제품 권한 무변경\n\n| 파일 | T1 전(V4) | T1 후(V4) | 전 실패 | 후 실패 |\n|---|---|---|---|---|')
for n in sorted(b):
    print('| `%s` | %s | %s | %d | %d |' % (n, a.get(n, {}).get('status'), b[n]['status'], len(a.get(n, {}).get('failed', [])), len(b[n].get('failed', []))))
