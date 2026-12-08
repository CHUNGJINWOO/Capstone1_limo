#!/usr/bin/env python3
"""[Claude-06] ① 대조(양성·음성·재현 충실도) 통과 시에만 ② 전체 로그 가용성 ③ 고장 행렬. 사용: run3.py [controls]"""
import json, sys
from harness import *

TR = load_traces()


def segments(step_s=40.0, before=30.0, after=60.0):
    for name, rows in TR.items():
        t0, t1 = rows[0][0], rows[-1][0]
        inj = t0 + before; i = 0
        while inj + after <= t1:
            seg = [x for x in rows if inj - before <= x[0] <= inj + after]
            yield name, seg, inj - seg[0][0], (1 if i % 2 == 0 else -1)
            inj += step_s; i += 1


def full(kind):
    out = {}
    for name, rows in TR.items():
        out[name] = run_segment(kind, rows, f_none, 0.0, 1)
    return out


def matrix(kind, fname, segs):
    tot = {'points': 0, 'p_points': 0, 'g_points': 0, 'p_false': 0, 'g_false': 0, 'p_max_s': 0.0, 'g_max_s': 0.0, 'bad': 0, 'latched': 0, 'gate_latched': 0}
    for name, seg, t_inj, sg in segs:
        r = run_segment(kind, seg, FAULTS[fname], t_inj, sg)
        tot['points'] += 1; tot['bad'] += r['bad']
        for k in ('p', 'g'):
            tot[k + '_false'] += r[k + '_false']
            if r[k + '_false']:
                tot[k + '_points'] += 1
                tot[k + '_max_s'] = max(tot[k + '_max_s'], r[k + '_span'][1] - r[k + '_span'][0])
        tot['latched'] += r['latched'] is not None; tot['gate_latched'] += r['gate_latched'] is not None
    return tot


def controls():
    segs = list(segments())
    fails = []
    def check(name, cond, info):
        print('%s %s: %s' % ('OK  ' if cond else 'FAIL', name, info), flush=True)
        if not cond:
            fails.append(name)
    for fname in FAULTS:
        a = matrix('ALWAYS', fname, segs)
        check('양성 ALWAYS ' + fname, a['bad'] > 0 and a['p_false'] == a['bad'], '참>20 %d개 중 probe 거짓 통과 %d개, gate %d개' % (a['bad'], a['p_false'], a['g_false']))
        n = matrix('NEVER', fname, segs)
        check('음성 NEVER ' + fname, n['p_false'] == 0 and n['g_false'] == 0, 'probe %d gate %d' % (n['p_false'], n['g_false']))
    l = matrix('LIM40', 'F1_const25_unaware', segs); check('양성 LIM40(40 ms 한도) F1', l['p_false'] > 0 and l['g_false'] > 0, 'probe %d gate %d' % (l['p_false'], l['g_false']))
    au = matrix('AUDIT', 'F4_step9x3_visible', segs); check('양성 AUDIT(추적 없음) F4', au['p_false'] > 0, 'probe %d, 지점 %d, 최장 %.1f s' % (au['p_false'], au['p_points'], au['p_max_s']))
    nv = full('NEVER'); check('음성 NEVER 가용성 0', all(v['p_ok'] == 0 and v['g_ok'] == 0 for v in nv.values()), '')
    a = full('A')
    for name, rows in TR.items():
        logged = sum(x[3] for x in rows) / len(rows); got = a[name]['p_ok'] / a[name]['n']
        check('재현 충실도 A %s' % name, abs(got - logged) <= 0.02, '로그 %.3f, 모형 %.3f' % (logged, got))
    print('대조 결과: %s' % ('모두 통과' if not fails else 'FAIL %s' % fails))
    return not fails


if __name__ == '__main__':
    ok = controls()
    if 'controls' in sys.argv[1:]:
        sys.exit(0 if ok else 1)
    if not ok:
        sys.exit('대조 실패: 본 비교를 실행하지 않음')
    result = {'availability': {}, 'faults': {}}
    print('\n== 가용성(고장 없음, θ=0, 실로그 지연 순서) == probe 통과 % / T-A 열림 % / 래치')
    for kind in ('A', 'B', 'C', 'rfc8', 'MARZ'):
        f = full(kind); result['availability'][kind] = f
        print('%-5s ' % kind + ' | '.join('%s %.1f/%.1f%s' % (n[5:], 100 * v['p_ok'] / v['n'], 100 * v['g_ok'] / v['n'],
              '' if not v['gate_latched'] else ' 래치 ' + v['gate_latched']) for n, v in f.items()), flush=True)
    segs = list(segments())
    print('\n== 고장 행렬: %d 주입 지점(각 90 s). [probe 거짓 지점/최장 s | gate 거짓 지점/최장 s] ==' % len(segs))
    for fname in FAULTS:
        line = '%-24s' % fname
        for kind in ('A', 'B', 'C', 'rfc8', 'MARZ', 'AUDIT'):
            t = matrix(kind, fname, segs); result['faults'].setdefault(fname, {})[kind] = t
            line += ' %s %d/%.1f|%d/%.1f ;' % (kind, t['p_points'], t['p_max_s'], t['g_points'], t['g_max_s'])
        print(line, flush=True)
    json.dump(result, open(sys.argv[1] if len(sys.argv) > 1 else 'runs/run3_r1.json', 'x'), indent=1, default=str)
