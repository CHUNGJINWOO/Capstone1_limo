#!/usr/bin/env python3
"""r3(terrain/) 와 r4 후보(terrain_r4_cand/: 칸의 점 '아래' 검사 추가)를 같은 입력에 적용해 비교. 연구용, 제어 미연결.

사용(ROS source 뒤): python3 -s -B tools/eval_r4_below.py <run_id>
묶음: base/robust(기존 합성, 규칙을 정할 때 본 것 포함), holdout_hole·holdout_flat(규칙을 고정한 뒤 처음 만드는 조건 — 이 파일에 실행 전에 정의),
      gazebo(저장된 gz_r2 캡처), real(실차 정지 기록 4건 프레임별; 정답 없음 → 위험·FREE 비율과 r3 대비 바뀐 칸만)
"""
import importlib.util
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain'))
sys.path.insert(0, str(ROOT / 'tools'))
import geometry as G                             # noqa: E402
import synth                                     # noqa: E402
import run_synth as R                            # noqa: E402


def load(tag, folder):
    spec = importlib.util.spec_from_file_location('analyze_' + tag, ROOT / folder / 'analyze.py')
    m = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = m
    spec.loader.exec_module(m)
    return m


V = {'r3': load('r3', 'terrain'), 'r4': load('r4', 'terrain_r4_cand')}
CAM = G.default_camera(height=0.185, pitch_down=0.04)
PICK = ('flat', 'ramp_up_10', 'ramp_down_10', 'on_ramp_up_10', 'stairs_up_05_30', 'stairs_down_10_30', 'drop_30', 'drop_06', 'hole', 'box_03', 'box_05')


def one(case):
    kind, name, spec = case
    if kind in ('base', 'robust'):
        sc = synth.scenes()[spec['scene']]
    elif kind == 'holdout_hole':
        x0, length, width, y0 = spec['x0'], spec['length'], spec['width'], spec['y0']
        f = lambda x, y: np.where((x > x0) & (x < x0 + length) & (np.abs(y - y0) < width / 2), -0.15, 0.0)
        sc = dict(f=f, safe=synth.flat, kind='DROP', slope=None)
    else:
        sc = dict(f=synth.flat, safe=synth.flat, kind='NONE', slope=None)
    true_cam, used = spec.get('true', CAM), spec.get('used', CAM)
    depth, up, frame = synth.render(sc['f'], true_cam, noise=spec.get('noise', sc.get('noise', 0.003)), dropout=sc.get('dropout', 0.02),
                                    invalid_region=sc.get('invalid_region'), seed=spec.get('seed', 0))
    if spec.get('g'):
        up = G.rot_y(math.radians(spec['g'])) @ up
    out = {'kind': kind, 'name': name}
    for tag, A in V.items():
        p = A.Params()
        r = A.analyze(depth, used, p, up=up)
        hz = R.ground_truth(sc, frame, p)
        seen = r['cls'] != A.BLIND
        h, s = hz & seen, ~hz & seen
        free, lethal = r['cost'] == A.FREE, r['cost'] == A.LETHAL
        out[tag] = dict(hazard=int(h.sum()), safe=int(s.sum()), false_safe=int((free & h).sum()), hazard_lethal=int((lethal & h).sum()),
                        false_alarm=int((lethal & s).sum()), safe_free=int((free & s).sum()))
    return out


def cases():
    S = synth.scenes()
    out = [('base', n, dict(scene=n)) for n in S]
    rob = []
    for h in (0.17, 0.20):
        for pitch in (0.0, 0.10):
            c = G.default_camera(h, pitch)
            rob.append(('mount_h%.2f_p%.2f' % (h, pitch), dict(true=c, used=c)))
    for dp in (-2.0, -1.0, 1.0, 2.0):
        rob.append(('pitch_err_%+.0f' % dp, dict(true=G.default_camera(0.185, 0.04 + math.radians(dp)))))
    for dh in (-0.02, 0.02):
        rob.append(('height_err_%+.0f' % (dh * 1000), dict(true=G.default_camera(0.185 + dh, 0.04))))
    for g in (-3.0, 3.0):
        rob.append(('gravity_err_%+.0f' % g, dict(g=g)))
    for seed in (1, 2, 3):
        rob.append(('seed_%d' % seed, dict(seed=seed)))
    out += [('robust', '%s/%s' % (c, n), dict(spec, scene=n)) for c, spec in rob for n in PICK]
    # holdout: 규칙 고정 뒤 처음 만드는 조건(기존 작은 구멍은 x0 0.9, 길이 0.10, 폭 0.16, y0 0, seed 0)
    for x0 in (0.63, 0.78, 0.97, 1.18):
        for length in (0.06, 0.08, 0.11, 0.13, 0.17):
            for width in (0.12, 0.22, 0.36):
                for y0 in (0.02, -0.09):
                    for seed, noise in ((11, 0.003), (12, 0.006)):
                        name = 'x%.2f_L%.2f_W%.2f_y%+.2f_n%.3f' % (x0, length, width, y0, noise)
                        out.append(('holdout_hole', name, dict(x0=x0, length=length, width=width, y0=y0, seed=seed, noise=noise)))
    for noise in (0.003, 0.006, 0.010):
        for seed in range(20, 40):
            out.append(('holdout_flat', 'n%.3f_s%d' % (noise, seed), dict(noise=noise, seed=seed)))
    return out


def gazebo():
    import gz_scenes as Z
    intr = dict(width=640, height=400, fx=320 / math.tan(Z.HFOV / 2), fy=320 / math.tan(Z.HFOV / 2), cx=320.0, cy=200.0)
    cam = G.Camera(rotation=G.optical_to_base(Z.PITCH), translation=np.array([Z.CAM_X, 0.0, Z.H]), **intr)
    res = []
    for name, sc in Z.scenes().items():
        f = ROOT / 'runs' / 'gz_r2' / 'cap' / (name + '.npz')
        if not f.exists():
            continue
        z = np.load(f)
        est = G.GravityEstimator(max_gap_s=0.2)
        up = None
        for row in z['imu']:
            u = est.update(row[0], row[1:4], row[4:7])
            up = u if u is not None else up
        fz, fs = Z.height_fn(sc['boxes']), Z.height_fn(sc['safe'])
        frame = synth.frame_on_terrain(fs if sc['kind'] != 'NONE' else fz) if not sc.get('rig_roll') and not sc.get('rig_pitch') else (
            G.rot_y(sc.get('rig_pitch', 0.0)) @ G.rot_x(sc.get('rig_roll', 0.0)), np.zeros(3))
        scx = dict(sc, f=fz, safe=fs, slope=sc.get('slope'))
        for k, d in enumerate(z['depth']):
            d = np.where(np.isfinite(d.astype(float)), d, np.nan)
            out = {'kind': 'gazebo', 'name': '%s/%d' % (name, k)}
            for tag, A in V.items():
                p = A.Params()
                r = A.analyze(d, cam, p, up=up)
                hz = R.ground_truth(scx, frame, p)
                seen = r['cls'] != A.BLIND
                h, s = hz & seen, ~hz & seen
                free, lethal = r['cost'] == A.FREE, r['cost'] == A.LETHAL
                out[tag] = dict(hazard=int(h.sum()), safe=int(s.sum()), false_safe=int((free & h).sum()), hazard_lethal=int((lethal & h).sum()),
                                false_alarm=int((lethal & s).sum()), safe_free=int((free & s).sum()))
            res.append(out)
    return res


def real():
    import calibrate_bag as CB
    from run_real_bags import BAGS
    out = {}
    for name, bag in BAGS.items():
        cal = CB.run(bag)
        e = cal.get('estimate') or {'height_m': 0.19, 'pitch_down_deg': 0.0, 'roll_deg': 0.0}
        depths, info, tf, _, _ = CB.read_bag(bag, 100)
        x_cam = float(CB.chain(tf, 'camera_link', 'base_footprint')[0, 3])
        cam = G.Camera(info.width, info.height, info.k[0], info.k[4], info.k[2], info.k[5],
                       rotation=G.optical_to_base(math.radians(e['pitch_down_deg']), math.radians(e['roll_deg'])),
                       translation=np.array([x_cam, 0.0, e['height_m']]))
        tot = {t: dict(cells=0, free=0, lethal=0) for t in V}
        new_lethal, free_to_other, other_change = 0, 0, 0
        for im in depths:
            d = np.frombuffer(bytes(im.data), np.uint16).reshape(im.height, im.width) * 1e-3
            d = np.where(d > 0, d, np.nan)
            costs = {}
            for tag, A in V.items():
                r = A.analyze(d, cam, A.Params(), up=np.array([0.0, 0.0, 1.0]))
                costs[tag] = r['cost']
                tot[tag]['cells'] += r['cost'].size
                tot[tag]['free'] += int((r['cost'] == A.FREE).sum())
                tot[tag]['lethal'] += int((r['cost'] == A.LETHAL).sum())
            A = V['r3']
            a, b = costs['r3'], costs['r4']
            new_lethal += int(((b == A.LETHAL) & (a != A.LETHAL)).sum())
            free_to_other += int(((a == A.FREE) & (b != A.FREE)).sum())
            other_change += int(((a != b) & (b == A.FREE)).sum())
        out[name] = dict(frames=len(depths), **tot, new_lethal_cells=new_lethal, lost_free_cells=free_to_other, gained_free_cells=other_change)
    return out


def summarize(rows):
    s = {}
    for r in rows:
        g = s.setdefault(r['kind'], {'cases': 0, 'changed_cases': 0, **{t: dict.fromkeys(r['r3'], 0) for t in V}})
        g['cases'] += 1
        g['changed_cases'] += int(r['r3'] != r['r4'])
        for t in V:
            for k, v in r[t].items():
                g[t][k] += v
    for g in s.values():
        for t in V:
            x = g[t]
            x['safe_free_frac'] = round(x['safe_free'] / max(x['safe'], 1), 4)
            x['false_alarm_frac'] = round(x['false_alarm'] / max(x['safe'], 1), 4)
            x['hazard_lethal_frac'] = round(x['hazard_lethal'] / max(x['hazard'], 1), 4) if x['hazard'] else None
    return s


def main():
    out = ROOT / 'runs' / sys.argv[1]
    out.mkdir(parents=False, exist_ok=False)
    with Pool(8) as pool:
        rows = pool.map(one, cases(), chunksize=2)
    rows += gazebo()
    rep = {'summary': summarize(rows), 'real': real()}
    (out / 'rows.json').write_text(json.dumps(rows, indent=1))
    (out / 'summary.json').write_text(json.dumps(rep, indent=1))
    print(json.dumps(rep, indent=1))
    worse = [r['kind'] + '/' + r['name'] for r in rows if r['r4']['false_safe'] > r['r3']['false_safe']]
    print('r4가 위험→안전을 늘린 조건:', len(worse), worse[:10])
    left = {}
    for r in rows:
        if r['r4']['false_safe']:
            left.setdefault(r['kind'], []).append((r['name'], r['r3']['false_safe'], r['r4']['false_safe']))
    (out / 'remaining_false_safe.json').write_text(json.dumps(left, indent=1))
    for k, v in left.items():
        print('남은 위험→안전', k, '조건', len(v), '예', v[:8])


if __name__ == '__main__':
    main()
