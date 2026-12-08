#!/usr/bin/env python3
"""[Claude-06] CLI SAVE 판정과 참값 대조(sim, 읽기만): run마다 cli_save의 SAVE 줄·hit_fraction·같은 측정의 절대 판정(before.json)과
저장 시각(before.json 파일 시각) gt 자세 대 저장 TF 자세의 차이. 스폰 = map 원점 전제. 사용: python3 -I save_vs_truth.py"""
import json, math, re
from pathlib import Path
E = Path(__file__).resolve().parents[2]
print('| run | SAVE | hit | 절대 판정(같은 측정) | 탐색 자세 차 m | TF-참값 위치 m | yaw deg | 저장 전후 gt 이동 m |')
print('|---|---|---|---|---|---|---|---|')
rows = []
for log in sorted(E.glob('d7_c05_*/*/runs/*/cli_save.log')):
    run = log.parent
    line = next((l for l in reversed(log.read_text(errors='replace').splitlines()) if l.startswith('SAVE_')), None)
    if not line:
        continue
    kind = line.split()[0] + ('' if line.startswith('SAVE_OK') else ' ' + (line.split()[1] if len(line.split()) > 1 else ''))
    bf = run / 'cli_save/before.json'
    hit = verdict = diff = err = dyaw = mv = None
    if bf.is_file():
        b = json.loads(bf.read_text()); hit = b['scores'].get('hit_fraction'); verdict = '%s/%s pass=%s' % (b['alignment'], b.get('reason'), b['pass']); diff = b.get('diff_m')
        try:
            gt = [[float(v) for v in l.split(',')] for l in (run / 'gt.csv').read_text().split()]
            m = bf.stat().st_mtime
            r = min(gt, key=lambda r: abs(r[0] - m))
            p = b['tf_pose']
            if abs(r[0] - m) < 1.0:
                err = math.hypot(r[1] - p[0], r[2] - p[1]); a = r[3] - math.radians(p[2]); dyaw = abs(math.degrees(math.atan2(math.sin(a), math.cos(a))))
                near = [q for q in gt if abs(q[0] - m) < 3]; mv = max(math.hypot(q[1] - r[1], q[2] - r[2]) for q in near)
        except (OSError, ValueError):
            pass
    name = '%s/%s' % (run.parts[-3], run.name)
    rows.append((name, kind, hit, verdict, diff, err, dyaw, mv, b['pass'] if bf.is_file() else None))
    f = lambda v, n=3: '-' if v is None else ('%.*f' % (n, v))
    print('| %s | %s | %s | %s | %s | %s | %s | %s |' % (name, kind, f(hit, 2), verdict or '-', f(diff), f(err), f(dyaw, 1), f(mv, 3)))
ok = [r for r in rows if r[1] == 'SAVE_OK' and r[5] is not None]
print('\nSAVE 결과 %d, SAVE_OK(참값 대조 가능) %d' % (len(rows), len(ok)))
for t in (0.12, 0.25, 0.5, 1.0):
    print('SAVE_OK 중 TF-참값 > %.2f m: %d' % (t, sum(r[5] > t for r in ok)))
print('SAVE_OK 중 같은 측정의 절대 판정 pass=false: %d' % sum(not r[8] for r in ok))
fail = [r for r in rows if r[1] != 'SAVE_OK' and r[5] is not None]
print('SAVE 실패(참값 대조 가능) %d, 그중 TF-참값 ≤ 0.25 m: %d' % (len(fail), sum(r[5] <= 0.25 for r in fail)))
for label, g in (('pass=true', [r for r in rows if r[8] and r[5] is not None]), ('pass=false', [r for r in rows if r[8] is False and r[5] is not None])):
    if g:
        e = sorted(r[5] for r in g); print('절대 판정 %s: n=%d TF-참값 중앙 %.3f 최대 %.3f' % (label, len(e), e[len(e) // 2], e[-1]))
