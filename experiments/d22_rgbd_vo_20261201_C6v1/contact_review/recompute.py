#!/usr/bin/env python3
"""[Claude-06] 상자 접촉 독립 재계산(d7 원본은 읽기만). 사용: python3 -s -B recompute.py > 출력
상자 위치 = ctl/box.N.request(world) - spawn(0.01 m 반올림으로 obstacle.json과 대조), 로봇 = gt.csv, 상자 요청 시각 이후 전체.
M1 정확한 두 사각형 거리(표본) / M2 M1 + 표본 사이 보간 / M3 중심-상자 표면 거리 / M4 수정 도구의 footprint_separation(0.7 m)"""
import ast, json, math, re, sys
from pathlib import Path
import numpy as np
D7 = Path(__file__).resolve().parents[2] / 'd7_c05_stall_restore_cliff_20261130_Q2v7'
HL, HW, B = 0.145, 0.115, 0.15
src = (D7 / 'harness_fix_1201/tests/gazebo/automap_driver.py').read_text()
fn = next(n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name == 'footprint_separation')
ns = dict(math=math, HALF_L=HL, HALF_W=HW, BOX_HALF=B)
exec(ast.get_source_segment(src, fn), ns)

def corners(P, hl, hw):
    c, s = np.cos(P[:, 2])[:, None], np.sin(P[:, 2])[:, None]
    u = np.array([hl, -hl, -hl, hl]); v = np.array([hw, hw, -hw, -hw])
    return np.stack([P[:, 0:1] + c * u - s * v, P[:, 1:2] + s * u + c * v], axis=2)

def exact(P, bx, by):
    R = corners(P, HL, HW)
    Q = np.broadcast_to(corners(np.array([[bx, by, 0.0]]), B, B), R.shape)
    sep = np.zeros(len(P), bool)
    for ang in (np.zeros(len(P)), np.full(len(P), math.pi / 2), P[:, 2], P[:, 2] + math.pi / 2):
        ax = np.stack([np.cos(ang), np.sin(ang)], 1)[:, None, :]
        a, b = (R * ax).sum(2), (Q * ax).sum(2)
        sep |= (a.max(1) < b.min(1)) | (b.max(1) < a.min(1))
    def vseg(V, E):
        p0 = E[:, None, :, :]; d = (np.roll(E, -1, 1) - E)[:, None, :, :]
        w = V[:, :, None, :] - p0
        t = np.clip((w * d).sum(3) / (d * d).sum(3), 0, 1)[..., None]
        return np.sqrt(((w - t * d) ** 2).sum(3)).min((1, 2))
    return np.where(sep, np.minimum(vseg(R, Q), vseg(Q, R)), 0.0)

def read_gt(p):
    out, bad = [], 0
    for l in p.read_text(errors='replace').split('\n'):
        if not l.strip(): continue
        try: v = [float(x) for x in l.split(',')]
        except ValueError: bad += 1; continue
        if len(v) < 4 or not all(map(math.isfinite, v[:4])): bad += 1; continue
        out.append(v[:4])
    return np.array(out), bad

claimed = {}
for l in (D7 / 'harness_fix_1201/CONTACT_RECHECK_table.md').read_text().split('\n'):
    c = [x.strip() for x in l.split('|')]
    if len(c) > 8 and c[2].isdigit():
        claimed[(c[1], int(c[2]))] = (None if c[3] == '-' else float(c[3]))
runs = sorted({p.parent.parent for p in D7.rglob('ctl/box.*.request')} | {p.parent for p in D7.rglob('obstacle.json')})
rows, nodata = [], []
for run in runs:
    name = '%s/%s' % (run.relative_to(D7).parts[0], run.name)
    reqs = {int(p.name.split('.')[1]): p for p in run.glob('ctl/box.*.request')}
    try: boxes = {b['n']: b for b in json.loads((run / 'obstacle.json').read_text())['boxes']}
    except (OSError, ValueError, KeyError): boxes = {}
    gtp = run / 'gt.csv'
    gt, bad = read_gt(gtp) if gtp.is_file() else (np.empty((0, 4)), 0)
    spawn = None
    for n, b in boxes.items():
        if n in reqs:
            w = reqs[n].read_text().split()
            spawn = (float(w[0]) - b['xy'][0], float(w[1]) - b['xy'][1]); break
    for n in sorted(set(reqs) | set(boxes)):
        b = boxes.get(n)
        done = run / ('ctl/box.%d.done' % n)
        ok = done.is_file() and 'data: true' in done.read_text(errors='replace')
        w = reqs[n].read_text().split() if n in reqs else None
        size = None if w is None else float(w[2])
        if b is not None: xy, t0, how = b['xy'], b['t'], 'obstacle.json'
        elif w is not None:
            sp = spawn or (10.09, -6.98)
            xy, t0, how = (float(w[0]) - sp[0], float(w[1]) - sp[1]), reqs[n].stat().st_mtime, '요청 파일만(spawn %s, 시각=파일 mtime)' % ('추정' if spawn is None else '같은 run')
        mis = None if (b is None or w is None) else math.hypot(float(w[0]) - spawn[0] - xy[0], float(w[1]) - spawn[1] - xy[1])
        r = dict(run=name, n=n, ok=ok, how=how, size=size, pos_mismatch=mis, bad=bad, in_table=(name, n) in claimed, claim=claimed.get((name, n)))
        P = gt[gt[:, 0] >= t0] if len(gt) else gt
        if len(P) == 0:
            r.update(m1=None); nodata.append((name, n, 'gt 없음/요청 뒤 표본 없음')); rows.append(r); continue
        xyz = P[:, 1:4]
        d1 = exact(xyz, *xy)
        near = np.hypot(xyz[:, 0] - xy[0], xyz[:, 1] - xy[1]) < 0.8
        r['approach'] = bool(near.any())
        r['m1'] = float(d1.min()); r['t1'] = float(P[d1.argmin(), 0] - t0)
        idx = np.nonzero(near[:-1] | near[1:])[0]
        m2, jump, gap = r['m1'], 0.0, 0.0
        if len(idx):
            a, c = xyz[idx], xyz[idx + 1]
            dxy = np.hypot(*(c[:, :2] - a[:, :2]).T)
            jump, gap = float(dxy.max()), float((P[idx + 1, 0] - P[idx, 0]).max())
            dyaw = (c[:, 2] - a[:, 2] + math.pi) % (2 * math.pi) - math.pi
            k = np.clip(np.ceil((dxy + 0.19 * np.abs(dyaw)) / 0.002), 1, 200).astype(int)
            I = []
            for i in np.nonzero((k > 1) & (dxy < 0.2))[0]:
                f = (np.arange(1, k[i]) / k[i])[:, None]
                step = np.array([c[i, 0] - a[i, 0], c[i, 1] - a[i, 1], dyaw[i]])
                I.append(a[i] + f * step)
            if I: m2 = min(m2, float(exact(np.concatenate(I), *xy).min()))
        r.update(m2=m2, jump=jump, gap=gap)
        du = np.maximum(np.abs(xyz[:, 0] - xy[0]) - B, 0); dv = np.maximum(np.abs(xyz[:, 1] - xy[1]) - B, 0)
        r['m3'] = float(np.hypot(du, dv).min())
        r['m4'] = ns['footprint_separation'](P.tolist(), *xy)
        end = max((p.stat().st_mtime for p in run.glob('result_*.json')), default=None)
        r['result'] = end is not None
        r['gt_end_short'] = None if end is None else float(end - gt[-1, 0])
        wm = None if b is None else b.get('min_footprint_separation_m')
        r['watch'] = wm
        rows.append(r)
json.dump(rows, open(Path(__file__).parent / sys.argv[1], 'x'), ensure_ascii=False, indent=0)
have = [r for r in rows if r.get('m1') is not None]
ap = [r for r in have if r['approach']]
print('run %d, 상자 %d, 계산 가능 %d, 접근(0.8 m) %d, Claude-05 표 항목 %d' % (len(runs), len(rows), len(have), len(ap), len(claimed)))
for th in (0.0, 0.005, 0.01):
    for k in ('m1', 'm2', 'm4'):
        s = [r for r in ap if r[k] is not None and r[k] <= th + 1e-12]
        print('%s <= %.3f: %d건' % (k, th, len(s)))
print('m3(중심-표면) < 0.115(겹침 확실): %d건, < 0.12: %d건' % (sum(r['m3'] < 0.115 for r in ap), sum(r['m3'] < 0.12 for r in ap)))
print('\n# 어느 방법이든 <=0.01 또는 중심<0.12')
for r in ap:
    if min(r['m1'], r['m2']) <= 0.01 or (r['m4'] is not None and r['m4'] <= 0.01) or r['m3'] < 0.12:
        print('%s #%d m1 %.4f m2 %.4f m3 %.4f m4 %s 창 %s C05 %s t+%.1f s ok=%s' % (r['run'], r['n'], r['m1'], r['m2'], r['m3'], None if r['m4'] is None else round(r['m4'], 4), None if r['watch'] is None else round(r['watch'], 4), r['claim'], r['t1'], r['ok']))
print('\n# C05 표와 불일치(|m1-표|>0.006 또는 접촉 구분 다름)')
for r in rows:
    if r['claim'] is not None and r.get('m1') is not None and (abs(r['m1'] - r['claim']) > 0.006 or (r['m1'] <= 0.005) != (r['claim'] <= 0.005)):
        print(r['run'], r['n'], 'm1', round(r['m1'], 4), '표', r['claim'])
print('\n# C05 표에 없는 상자 요청')
for r in rows:
    if not r['in_table']:
        print(r['run'], r['n'], r['how'], 'ok=%s result=%s' % (r['ok'], r.get('result')), 'm1', None if r.get('m1') is None else round(r['m1'], 4), 'm2', None if r.get('m2') is None else round(r['m2'], 4), '접근', r.get('approach'))
print('\n# 표에만 있고 원자료 항목 없음', sorted(set(claimed) - {(r['run'], r['n']) for r in rows}))
print('# 자료 없음', nodata)
print('# 접근 안 함', [(r['run'], r['n'], round(r['m1'], 2)) for r in have if not r['approach']])
print('# 삽입 실패(done 없음/false)', [(r['run'], r['n']) for r in rows if not r['ok']])
print('# result_*.json 없음', sorted({r['run'] for r in rows if r.get('result') is False}))
print('# 파손/비유한 gt 줄', sorted({(r['run'], r['bad']) for r in rows if r['bad']}))
print('# 상자 크기', sorted({r['size'] for r in rows if r['size'] is not None}), '위치 대조 최대 %.4f m' % max(r['pos_mismatch'] or 0 for r in rows))
print('# 상자 근처 gt 표본 간격 최대 %.2f s, 이동 최대 %.3f m' % (max(r['gap'] for r in ap), max(r['jump'] for r in ap)))
print('# result 시각보다 gt가 5 s 넘게 일찍 끝남', [(r['run'], r['n'], round(r['gt_end_short'], 1)) for r in have if r.get('gt_end_short') is not None and r['gt_end_short'] > 5][:20])
