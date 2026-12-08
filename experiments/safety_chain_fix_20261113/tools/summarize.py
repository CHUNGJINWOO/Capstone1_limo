#!/usr/bin/env python3
"""Build docs/RESULTS_<run_id>.md from runs/<run_id>/{baseline,fixed}/*/result.json (measured values only; nothing is re-judged here)."""
import json, os, sys
WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); rid = sys.argv[1]; extra = sys.argv[2:]
def load(run, variant):
    d = os.path.join(WS, 'runs', run, variant); out = {}
    if os.path.isdir(d):
        for n in sorted(os.listdir(d)):
            f = os.path.join(d, n, 'result.json')
            if os.path.exists(f): out[n] = json.load(open(f))
    return out
import os as _o
B, F = load(rid, 'baseline'), load(_o.environ.get('FIXED_RUN', rid), _o.environ.get('FIXED_VARIANT', 'fixed'))      # FIXED_RUN: take the fixed results from another run id
for r in extra:
    for n, v in load(r, 'fixed').items(): F[n + f' [{r}]'] = v
    for n, v in load(r, 'baseline').items(): B[n + f' [{r}]'] = v
names = sorted(set(B) | set(F), key=lambda n: (n[0] != 'R', n))
L = [f'# 하네스 결과 비교 (run `{rid}`' + (', 보충 ' + ', '.join(extra) if extra else '') + ')', '',
     '합성 로봇과 합성 센서를 쓴 노트북 시험이다. 실차·Gazebo 결과가 아니다. 판정은 측정된 토픽과 로봇 상태에서 나온 값이며, `MEASURED/UNVERIFIED`는 통과로 세지 않는다.', '',
     '| 시나리오 | 수정 전 | 수정 후 | 최소 간격 전/후 (m) |', '|---|---|---|---|']
cnt = {'baseline': {}, 'fixed': {}}
for n in names:
    b, f = B.get(n), F.get(n)
    for k, v in (('baseline', b), ('fixed', f)):
        if v: cnt[k][v['verdict']] = cnt[k].get(v['verdict'], 0) + 1
    L.append(f"| {n} | {b['verdict'] if b else '-'} | {f['verdict'] if f else '-'} | {b['min_gap_m'] if b else '-'} / {f['min_gap_m'] if f else '-'} |")
L += ['', f"합계 — 수정 전: {cnt['baseline']}, 수정 후: {cnt['fixed']}", '', '## 시나리오별 측정 내용', '']
for n in names:
    b, f = B.get(n), F.get(n); w = (f or b)['what']
    L += [f'### {n}', '', w, '']
    if b: L.append(f"- 수정 전 **{b['verdict']}**: {b['detail']}")
    if f: L.append(f"- 수정 후 **{f['verdict']}**: {f['detail']}")
    if f:
        fs = [f"{t:+.2f}s {st}" + (f" {rs}" if rs else '') for t, st, rs in f['gate_states'] if t > 0][:6]
        if fs: L.append(f"- 수정 후 Gate 상태 변화: {'; '.join(fs)}")
    L.append('')
open(os.path.join(WS, 'docs', _o.environ.get('OUT_NAME', f'RESULTS_{rid}.md')), 'w').write('\n'.join(L)); print('\n'.join(L[:6 + len(names) + 3]))
