#!/usr/bin/env python3
"""[Claude-05 12-01] 지난 run 전부를 3차 판정으로 다시 계산한다(읽기만, 기존 판정·표는 바꾸지 않는다).
상자 접촉(외형 sim·real), 벽·가구 접촉(전체 기록), 기록 누락, 그리고 2차 재계산 표와 달라진 상자 판정.
사용(Q2v7 폴더에서): nice -n 10 python3 -s -B harness_fix3_1201/recheck_v3.py <결과 폴더(새로 만든다)>"""
import collections
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'tests/gazebo'))
import contact_judge as J  # noqa: E402
import run_data  # noqa: E402
import stream_check as S  # noqa: E402
import world_geom as W  # noqa: E402

repo = next(p for p in HERE.parents if (p / 'capstone_ws').is_dir())
out = Path(sys.argv[1])
out.mkdir(parents=True)                                    # 있으면 실패: 이전 결과를 덮어쓰지 않는다
worlds = W.Worlds(repo)
used = {}
before = {}
for line in (HERE.parent / 'harness_fix2_1201/CONTACT_RECHECK_V3_table.md').read_text().splitlines():
    f = [c.strip() for c in line.split('|')]
    if len(f) > 5 and f[2].isdigit():
        before[(f[1], int(f[2]))] = f[3]

results = []
for run in sorted(p for p in Path('.').glob('*/runs/*') if p.is_dir()):
    boxes, why = run_data.judge_run(run)
    gt = J.read_gt(run / 'gt.csv')
    world, cache = worlds.for_run(run)
    used[str(W.run_world_path(run, repo))] = world
    walls = W.static_contact(gt, world, W.run_origin(run), cache)
    record = S.check_run(run, run_data.window(run))
    results.append({'run': str(run), 'world_sha256': world['world_sha256'], 'box_reason': why, 'box_plan': run_data.box_plan(run),
                    'boxes': [{'n': n, **r} for n, r, _ in boxes], 'walls': walls, 'record': record})
    print(run, [r['status'] for _, r, _ in boxes], {k: v['status'] for k, v in walls.items()}, record['complete'], flush=True)

(out / 'recheck.json').write_text(json.dumps({'worlds': {p: {k: w[k] for k in ('world_sha256', 'meshes', 'excluded')}
                                                         for p, w in used.items()}, 'runs': results}, ensure_ascii=False, indent=1))

md = ['# 3차 재계산 (참값 + 외형 두 가지, sim, 읽기만)', '',
      '외형: sim = 모의 충돌 형상 0.29 × 0.23 m(모의에서 일어난 일), real = 저장소 URDF·메시의 0.322 × 0.217 m(같은 궤적에 투영, 실측 아님).', '']
count = {k: collections.Counter() for k in ('sim', 'real')}
changed, rows = [], []
for r in results:
    for b in r['boxes']:
        per = b.get('outlines') or {}
        for k in count:
            count[k][per[k]['status'] if k in per else b['status']] += 1
        old = before.get((r['run'], b['n']))
        if old != b['status']:
            changed.append((r['run'], b['n'], old, b['status'], per))
        rows.append('| %s | %d | %s | %s | %s |' % (r['run'], b['n'], b['status'], *[
            '-' if k not in per else '%s %.4f (하한 %.4f)' % (per[k]['status'], per[k]['separation_m'], per[k]['lower_bound_m'])
            for k in ('sim', 'real')]))
md += ['## 상자', '- 상자 %d건. sim: %s' % (len(rows), dict(count['sim'])), '- real(투영): %s' % dict(count['real']), '',
       '### 2차 재계산과 전체 상태가 달라진 상자 %d건' % len(changed), '| run | 상자 | 2차 | 3차 | sim | real |', '|---|---|---|---|---|---|']
for run, n, old, new, per in changed:
    md.append('| %s | %d | %s | %s | %s | %s |' % (run, n, old, new, *[per.get(k, {}).get('status', '-') for k in ('sim', 'real')]))

md += ['', '## 벽·가구 (전체 기록, 지난 판정에는 없던 점검)']
for k in ('sim', 'real'):
    c = collections.Counter(r['walls'][k]['status'] for r in results)
    md += ['- %s: %s' % (k, dict(c))]
md += ['', '| run | sim | real |', '|---|---|---|']
for r in results:
    if any(v['status'] != 'CLEAR' for v in r['walls'].values()):
        md.append('| %s | %s | %s |' % (r['run'], *[
            '%s %s' % (v['status'], v.get('reason') or ('%s %.4f' % (v.get('object'), v['separation_m'])))
            for v in (r['walls']['sim'], r['walls']['real'])]))

bad = collections.Counter()
md += ['', '## 기록 누락', '- 완전 %d / %d run' % (sum(r['record']['complete'] for r in results), len(results))]
lines = ['', '| run | 문제 |', '|---|---|']
for r in results:
    rec = r['record']
    if rec['complete']:
        continue
    items = ['%s=%s' % (k, v['status']) for k, v in rec['streams'].items() if v['status'] not in ('OK', 'NO_WINDOW')]
    if rec['window'] is None:
        items.append('NO_WINDOW')
    if (rec['after_end'] or {}).get('flag'):
        items.append('MOTION_AFTER_END(%s)' % rec['after_end'])
    bad.update(i.split('(')[0] for i in items)
    lines.append('| %s | %s |' % (r['run'], ', '.join(items)))
md += ['- 문제 종류별 run 수: %s' % dict(bad)] + lines
md += ['', '## 상자 전체', '| run | 상자 | 전체 | sim | real |', '|---|---|---|---|---|'] + rows
(out / 'RECHECK_V3.md').write_text('\n'.join(md) + '\n')
