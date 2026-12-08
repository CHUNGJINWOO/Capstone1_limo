#!/usr/bin/env python3
"""재생 시험 원자료(npz)를 같은 방법으로 지표화한다. 사용(ROS setup 셸): metrics.py <runs/실행> <원본 bag> [새 출력 json]
학습 메모
  * 참값이 없다. fit/ray 는 '지금 자세에서 스캔이 저장 지도와 얼마나 맞는가'(Agent 확정 판정과 같은 정의의 정합률, 광선 일치율)이고
    정확도가 아니다. 틀린 자리에서도 비슷한 벽이면 높을 수 있다. 추정기 사이 차이·기록 당시 SLAM 자세와의 차이도 '서로의 차이'다.
  * odom_only 는 비교용 대조군: 초기 위치에서 EKF 이동만 이어 붙인 자세. 지표가 보정 효과를 구분하는지 보는 기준이다.
  * 데이터가 없으면 insufficient 로 적고 통과로 세지 않는다.
"""
import json, math, sys
from pathlib import Path
import numpy as np
sys.dont_write_bytecode = True
H = Path(__file__).resolve().parent
sys.path.insert(0, str(H))
from initpose import load_map, Localizer
from refpose import comp, inv

wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
BL = (0.103, 0.0, 0.0)

def series(run, mapdir):
    z = np.load(run, allow_pickle=False)
    mo, ob, st, S, init = z['mo'], z['ob'], z['scan_t'], z['scans'], z['init']
    if len(mo) < 10 or len(st) < 50:
        return None
    ob = ob[np.argsort(ob[:, 1])]; oyaw = np.unwrap(ob[:, 4])
    odom = lambda t: (np.interp(t, ob[:, 1], ob[:, 2]), np.interp(t, ob[:, 1], ob[:, 3]), float(wrap(np.interp(t, ob[:, 1], oyaw))))
    loc = Localizer(*load_map(mapdir), base_laser=BL)
    t0 = st[0, 0]
    m0 = comp(tuple(init), inv(odom(st[0, 1])))
    rows = []; i = -1; last = -1e9
    for k in range(len(st)):
        tr, ts, amin, ainc, rmin, rmax = st[k]
        while i + 1 < len(mo) and mo[i + 1, 0] <= tr: i += 1
        if i < 0 or tr - last < 0.5: continue
        last = tr
        o = odom(ts)
        r = S[k].astype(np.float64); a = amin + np.arange(r.size) * ainc
        ok = np.isfinite(r) & (r > rmin) & (r < min(rmax * .98, 12.0))
        if ok.sum() < 30: continue
        r, a = r[ok], a[ok]
        out = [tr - t0]
        for corr in (tuple(mo[i, 2:5]), m0):
            b = comp(corr, o); l = comp(b, BL)
            out += [b[0], b[1], b[2], loc.ratio(l[0], l[1], l[2], r, a), loc.ray(l[0], l[1], l[2], r, a)]
        # map->odom 보정이 로봇 위치에 준 변화(직전 표본의 보정과 비교)
        prev = rows[-1][-1] if rows else tuple(mo[i, 2:5])
        p, q = comp(prev, o), comp(tuple(mo[i, 2:5]), o)
        out += [math.hypot(p[0] - q[0], p[1] - q[1]), abs(float(wrap(p[2] - q[2]))), tuple(mo[i, 2:5])]
        rows.append(out)
    R = np.array([r[:-1] for r in rows])
    return dict(R=R, pose=z['pose'], t0=t0, dur=float(st[-1, 0] - t0), meta=json.loads(str(z['meta'])), first_tf_s=float(mo[0, 0] - t0))

def first_run(t, good, need_s):
    start = None
    for ti, g in zip(t, good):
        start = (ti if start is None else start) if g else None
        if start is not None and ti - start >= need_s: return round(float(ti), 1)
    return None

def episodes(t, bad, need_s):
    n = 0; start = None; done = False
    for ti, b in zip(t, bad):
        if not b: start, done = None, False; continue
        start = ti if start is None else start
        if not done and ti - start >= need_s: n += 1; done = True
    return n

def summarize(s, cpu_file):
    R = s['R']; t = R[:, 0]
    pct = lambda x: [round(float(v), 3) for v in np.percentile(x, (5, 50, 95))]
    o = dict(samples=len(R), duration_s=round(s['dur'], 1), first_tf_s=round(s['first_tf_s'], 1))
    for name, c in (('estimator', 1), ('odom_only', 6)):
        fit, ray = R[:, c + 3], R[:, c + 4]
        o[name] = dict(fit_p5_p50_p95=pct(fit), ray_p5_p50_p95=pct(ray), frac_fit_ge_060=round(float((fit >= .6).mean()), 3),
                       frac_fit_lt_040=round(float((fit < .4).mean()), 3), loss_episodes_3s=episodes(t, fit < .4, 3.0),
                       fit_ok_5samples_at_s=first_run(t, fit >= .6, 2.0))
    dp, dy = R[:, 11], R[:, 12]
    o['corr_steps_over_20cm_or_10deg'] = int(((dp > .2) | (dy > math.radians(10))).sum())
    o['corr_step_max_m_deg'] = [round(float(dp.max()), 2), round(math.degrees(float(dy.max())), 1)]
    P = s['pose']
    if s['meta']['estimator'] == 'amcl' and len(P):
        cov = (P[:, 4] <= .25) & (P[:, 5] <= .25) & (P[:, 6] <= .30)
        o['amcl_cov'] = dict(poses=len(P), frac_cov_ok=round(float(cov.mean()), 3), first_cov_ok_s=None if not cov.any() else round(float(P[cov][0, 0] - s['t0']), 1))
    elif len(P):
        o['pose_cov'] = dict(poses=len(P), cov_xx_p50=round(float(np.median(P[:, 4])), 4), cov_yaw_p50=round(float(np.median(P[:, 6])), 4))
    c = {}
    for line in open(cpu_file):
        d = json.loads(line)
        if 'cpu_s' in d: c.setdefault(d['name'], []).append(d)
    o['cpu'] = {k: dict(cpu_pct_of_1core=round(100 * (v[-1]['cpu_s'] - v[0]['cpu_s']) / max(1e-9, v[-1]['t'] - v[0]['t']), 1),
                        peak_rss_mb=round(max(x['rss_mb'] for x in v))) for k, v in c.items()}
    o['cpu_samples_gone'] = sum('gone' in l for l in open(cpu_file))
    o['graph'] = {k: s['meta'].get(k) for k in ('map_publishers', 'tf_publishers')}
    return o

def interp_pose(R, t, c=1):
    return np.array([np.interp(t, R[:, 0], R[:, c]), np.interp(t, R[:, 0], R[:, c + 1]), np.interp(t, R[:, 0], np.unwrap(R[:, c + 2]))])

def diff(A, B):
    t = np.arange(max(A[0, 0], B[0, 0]), min(A[-1, 0], B[-1, 0]), 1.0)
    a, b = interp_pose(A, t), interp_pose(B, t)
    d = np.hypot(a[0] - b[0], a[1] - b[1]); y = np.degrees(np.abs(wrap(a[2] - b[2])))
    return t, d, y

if __name__ == '__main__':
    run = Path(sys.argv[1]).resolve(); root = H.parents[2]
    priv = root / 'local_data/d41_loc_1205' / run.name
    res, S = {}, {}
    for d in sorted(p for p in run.iterdir() if (p / "variant.txt").is_file()):
        est, mapdir, *init = (d / 'variant.txt').read_text().split()
        npz = priv / d.name / 'result.npz'
        s = series(npz, mapdir) if npz.is_file() else None
        if s is None:
            res[d.name] = dict(status='insufficient'); continue
        S[d.name] = s
        res[d.name] = dict(kind=est, init=[float(v) for v in init], **summarize(s, d / 'cpu.jsonl'))
    # 변형 이름 규칙: <지도>_<추정기>_<p0|p1|p2>
    for k, s in S.items():
        m, e, p = k.split('_')
        base = S.get(f'{m}_{e}_p0')
        if base is not None and p != 'p0':
            t, d, y = diff(s['R'], base['R'])
            res[k]['recovered_to_p0_run_at_s'] = first_run(t, (d < .3) & (y < 10), 5.0)
            res[k]['end_diff_to_p0_m_deg'] = [round(float(d[-1]), 2), round(float(y[-1]), 1)]
        other = S.get(f'{m}_slamloc_p0')
        if e == 'amcl' and p == 'p0' and other is not None:
            t, d, y = diff(s['R'], other['R'])
            res[k]['diff_to_slamloc_p0'] = dict(m_p50_p95_max=[round(float(v), 2) for v in np.percentile(d, (50, 95, 100))], deg_p50_p95_max=[round(float(v), 1) for v in np.percentile(y, (50, 95, 100))])
    # 기록 당시 SLAM 자세와의 차이(같은 세션 지도 self 에서만 좌표계가 같다)
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    from refpose import yaw
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[2], storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    mo = ob = None; ref = []; t0 = None
    while r.has_next():
        tp, data, ts = r.read_next()
        if tp == '/scan' and t0 is None: t0 = ts
        if tp != '/tf': continue
        for tr in deserialize_message(data, TFMessage).transforms:
            p = (tr.transform.translation.x, tr.transform.translation.y, yaw(tr.transform.rotation))
            if (tr.header.frame_id, tr.child_frame_id) == ('map', 'odom'): mo = p
            if (tr.header.frame_id, tr.child_frame_id) == ('odom', 'base_footprint'):
                ob = p
                if mo and t0: ref.append(((ts - t0) * 1e-9, *comp(mo, ob)))
    ref = np.array(ref)
    for k, s in S.items():
        if k.startswith('self_'):
            t, d, y = diff(s['R'], ref)
            res[k]['diff_to_recorded_slam'] = dict(m_p50_p95_end=[round(float(v), 2) for v in (*np.percentile(d, (50, 95)), d[-1])], deg_p50_p95_end=[round(float(v), 1) for v in (*np.percentile(y, (50, 95)), y[-1])])
    out = Path(sys.argv[3]) if len(sys.argv) > 3 else run / 'metrics.json'
    with open(out, 'x') as f: json.dump(res, f, indent=1, ensure_ascii=False)
    for k, v in res.items():
        print(k, json.dumps({a: v[a] for a in v if a != 'init'}, ensure_ascii=False)[:700])
