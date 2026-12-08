"""합성 비교. 사용: python3 -s -B eval_synth.py <새 결과 폴더> (4 프로세스, 각 1스레드)"""
import json, math, sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np
import data, icp_lib as L, synth

SEEDS = range(5)


def one(job):
    name, seed = job
    scans, truth, imu = synth.generate(name, seed)
    out = {}
    for v, kw in L.VARIANTS.items():
        o = L.Odom(**kw, with_quality=v in ('base', 'p2l', 'combo'))
        est, frames = [], []
        prev_t = None
        for k, s in enumerate(scans):
            dg = None
            if kw.get('gyro') and prev_t is not None:
                dg = data.gyro_between(imu, prev_t, s.t)
            r = o.step(s.t, s, dg)
            prev_t = s.t
            est.append((r['x'], r['y'], r['yaw'], r['vx']))
            if k:
                T0, T1 = L.T_of(*truth[k - 1]), L.T_of(*truth[k])
                tx, ty, ta = L.se2(np.linalg.inv(T0) @ T1)
                frames.append(dict(ex=r['dx'] - tx, ey=r['dy'] - ty, ea=L.wrap(r['da'] - ta), tx=tx, dx=r['dx'], da=r['da'], ta=ta, q=r['q'], ms=r['ms'], vx=r['vx'], tvx=tx / 0.1))
        e = np.array(est)
        ex = np.array([f['ex'] for f in frames]); ey = np.array([f['ey'] for f in frames]); ea = np.array([f['ea'] for f in frames])
        def rpe(n=10):
            v_ = []
            for k in range(0, len(truth) - n):
                A = np.linalg.inv(L.T_of(*truth[k])) @ L.T_of(*truth[k + n])
                B = np.linalg.inv(L.T_of(*e[k, :3])) @ L.T_of(*e[k + n, :3])
                E = np.linalg.inv(A) @ B
                v_.append((math.hypot(E[0, 2], E[1, 2]), abs(math.atan2(E[1, 0], E[0, 0]))))
            return np.percentile(v_, 90, axis=0)
        r90 = rpe()
        true_f = sum(abs(f['tx']) for f in frames); true_a = sum(abs(f['ta']) for f in frames)
        # 처음 자세를 맞춘 끝 위치 오차(참값 시작 = 원점)
        out[v] = dict(end_pos=float(math.hypot(e[-1, 0] - truth[-1, 0], e[-1, 1] - truth[-1, 1])),
                      end_yaw=float(abs(L.wrap(e[-1, 2] - truth[-1, 2]))),
                      max_pos=float(np.hypot(e[:, 0] - truth[:, 0], e[:, 1] - truth[:, 1]).max()),
                      fwd_ratio=None if true_f < 0.2 else float(sum(f['dx'] for f in frames) / sum(f['tx'] for f in frames)),
                      yaw_ratio=None if true_a < 0.5 else float(sum(f['da'] for f in frames) / sum(f['ta'] for f in frames)),
                      fwd_len=float(sum(abs(f['dx']) for f in frames)),
                      rpe_t90=float(r90[0]), rpe_a90=float(r90[1]),
                      vx_err_std=float(np.std([f['vx'] - f['tvx'] for f in frames])),
                      ms_med=float(np.median([f['ms'] for f in frames])),
                      frames=[(float(f['ex']), float(f['ey']), float(f['ea']), f['q']) for f in frames] if v in ('base', 'p2l', 'combo') else None)
    return name, seed, out


if __name__ == '__main__':
    d = Path(sys.argv[1]); d.mkdir(parents=True)
    jobs = [(n, s) for n in synth.SCEN for s in SEEDS]
    res = {}
    with Pool(4) as p:
        for name, seed, out in p.imap_unordered(one, jobs):
            res.setdefault(name, {})[seed] = out
    json.dump(res, open(d / 'result.json', 'w'))
    keys = ('end_pos', 'end_yaw', 'fwd_ratio', 'yaw_ratio', 'rpe_t90', 'rpe_a90', 'vx_err_std')
    for name in synth.SCEN:
        print('\n== %s (seed %d개 중앙값; 끝 위치[m] 끝 yaw[rad] 전진비 회전비 1s RPE p90[m, rad] vx오차std)' % (name, len(res[name])))
        for v in L.VARIANTS:
            m = []
            for k in keys:
                a = [res[name][s][v][k] for s in res[name] if res[name][s][v][k] is not None]
                m.append('%s=%s' % (k, '-' if not a else '%.4f' % np.median(a)))
            print('  %-9s %s' % (v, ' '.join(m)))
