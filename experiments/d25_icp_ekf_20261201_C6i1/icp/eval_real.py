"""실기록 재생(참값 없음). 사용: python3 -s -B eval_real.py <새 결과 폴더>  (저장소 루트에서)
지표: ① 정지 구간(|바퀴 vx|<0.003, |gyro|<0.01이 3 s 이상) 위치 표류 m/min·vx 표준편차
② 회전 구간(|gyro 1 s 평균|>0.15) ICP 회전/자이로 적분 (gyro 쓰는 변형에는 독립 기준이 아님)
③ 직진 구간 ICP 전진/바퀴 적분(참값 아님: 바퀴 미끄러짐 가능)
④ 2 s 떨어진 두 스캔을 추정 상대 자세로 겹쳤을 때 점-직선 거리 중앙값과 5 cm 안 비율(자이로·바퀴와 무관, 퇴화 방향에는 둔감, 점-직선을 최적화하는 변형에 유리할 수 있음)"""
import json, math, sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np
sys.path.insert(0, 'experiments/d22_rgbd_vo_20261201_C6v1/ekf_slip/tools'); import common as C
sys.path.insert(0, str(Path(__file__).parent)); import data, icp_lib as L
from types import SimpleNamespace

BAGS = [('dev', p) for p in C.DEV_DRIVE if any(k in p for k in ('run_010', 'run_016', 'run_019', 'run_020', 'resumed'))] + \
       [('held', p) for p in C.HELD_DRIVE] + [('still', 'local_data/raw_results/limo_runs/20261130_field_192905/data/bag/bag_0.db3')] + \
       [('still', C.R + '20261113_run_%03d/bag/bag_0.db3' % n) for n in (9, 11, 12)]
VS = ('base', 'gyro', 'p2l', 'huber', 'lever0', 'combo', 'p2l_gyro')   # rel은 자세가 base와 같아 합성에서만 본다


def segments(mask, t, min_s):
    out, i, n = [], 0, len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j + 1 < n and mask[j + 1] and t[j + 1] - t[j] < 0.35:
                j += 1
            if t[j] - t[i] >= min_s:
                out.append((i, j))
            i = j + 1
        else:
            i += 1
    return out


def one(job):
    group, path = job
    scans, imu, odom, _ = data.load(path)
    t = np.array([s.t for s in scans])
    note = 'all'
    if group != 'still' and len(odom):       # 처음·끝의 긴 정지는 뺀다: 첫 움직임 20 s 전 ~ 마지막 움직임 20 s 뒤, 최대 4500 스캔(앞에서부터)
        mv = odom[(np.abs(odom[:, 1]) > 0.02) | (np.abs(odom[:, 2]) > 0.05), 0]
        i, j = np.searchsorted(t, (mv[0] - 20, mv[-1] + 20))
        scans, t = scans[i:min(j, i + 4500)], t[i:min(j, i + 4500)]
        note = '스캔 %d..%d' % (i, min(j, i + 4500))
    else:
        scans, t = scans[:1500], t[:1500]
        note = '앞 1500 스캔'

    def window(arr, col, a, b):
        if not len(arr):
            return None
        i, j = np.searchsorted(arr[:, 0], (a, b))
        return float(arr[i:j, col].mean()) if j - i >= 3 else None
    wz = np.array([np.nan if (v := window(imu, 1, x - 0.5, x + 0.5)) is None else v for x in t])
    wv = np.array([np.nan if (v := window(odom, 1, x - 0.5, x + 0.5)) is None else v for x in t])
    still = (np.abs(wz) < 0.01) & ((np.abs(wv) < 0.003) | (np.isnan(wv) & (group == 'still')))
    if not len(imu):
        still = np.ones(len(t), bool) if group == 'still' else np.zeros(len(t), bool)
    turn = np.abs(wz) > 0.15
    straight = (np.abs(wv) > 0.05) & (np.abs(wz) < 0.05)
    dg = [None] + [data.gyro_between(imu, a, b) for a, b in zip(t, t[1:])]
    pts_cache = {}
    res = {'n_scans': len(scans), 'dur': float(t[-1] - t[0]), 'used': note, 'v': {}}
    for v in VS:
        kw = L.VARIANTS[v]
        o = L.Odom(**kw)
        T = []; vx = []; ms = []
        for k, s in enumerate(scans):
            r = o.step(s.t, s, dg[k] if kw.get('gyro') else None)
            if r is None:
                T.append(T[-1] if T else np.eye(3)); vx.append(0.0); continue
            T.append(L.T_of(r['x'], r['y'], r['yaw'])); vx.append(r['vx']); ms.append(r['ms'])
        vx = np.array(vx)
        m = {}
        ss = segments(still, t, 3.0)
        if ss:
            dur = sum(t[j] - t[i] for i, j in ss)
            drift = sum(math.hypot(T[j][0, 2] - T[i][0, 2], T[j][1, 2] - T[i][1, 2]) for i, j in ss)
            idx = np.concatenate([np.arange(i, j + 1) for i, j in ss])
            m['still'] = dict(sec=float(dur), drift_m_per_min=float(drift / dur * 60), vx_std=float(vx[idx].std()), vx_p99=float(np.percentile(np.abs(vx[idx]), 99)))
        rot = []
        for i, j in segments(turn, t, 1.0):
            g = [dg[k] for k in range(i + 1, j + 1)]
            if any(x is None for x in g) or abs(sum(g)) < 0.35:
                continue
            d = sum(L.wrap(math.atan2(T[k][1, 0], T[k][0, 0]) - math.atan2(T[k - 1][1, 0], T[k - 1][0, 0])) for k in range(i + 1, j + 1))
            rot.append((d / sum(g), abs(sum(g))))
        if rot:
            r_ = np.array(rot)
            m['rot'] = dict(n=len(rot), ratio_med=float(np.median(r_[:, 0])), ratio_p10=float(np.percentile(r_[:, 0], 10)), ratio_p90=float(np.percentile(r_[:, 0], 90)), rad=float(r_[:, 1].sum()))
        fw = []
        for i, j in segments(straight, t, 2.0):
            a, b = np.searchsorted(odom[:, 0], (t[i], t[j]))
            wd = float(np.trapz(odom[a:b, 1], odom[a:b, 0]))
            if abs(wd) < 0.15:
                continue
            fx = sum((np.linalg.inv(T[k - 1]) @ T[k])[0, 2] for k in range(i + 1, j + 1))
            fw.append((fx / wd, abs(wd)))
        if fw:
            f_ = np.array(fw)
            m['fwd'] = dict(n=len(fw), ratio_med=float(np.median(f_[:, 0])), ratio_p10=float(np.percentile(f_[:, 0], 10)), m=float(f_[:, 1].sum()))
        al = []
        for k in range(0, len(scans) - 20, 10):
            if still[k] and still[k + 20]:
                continue
            if t[k + 20] - t[k] > 2.5:
                continue
            if k not in pts_cache:
                p0 = L.base_points(SimpleNamespace(laser_x_offset=0.103), scans[k]); pts_cache[k] = (p0, L.normals(p0))
            p0, n0 = pts_cache[k]
            if (k, 'b') not in pts_cache:
                pts_cache[(k, 'b')] = L.base_points(SimpleNamespace(laser_x_offset=0.103), scans[k + 20])
            p1 = pts_cache[(k, 'b')]
            ok = np.isfinite(n0[:, 0]) if len(p0) else []
            if len(p0) < 40 or len(p1) < 40 or ok.sum() < 30:
                continue
            rel = np.linalg.inv(T[k]) @ T[k + 20]
            if v == 'lever0':                       # 장착 오프셋을 무시한 추정도 같은(올바른) 점 좌표에서 채점
                pass
            tr, nn, d2 = L.correspond(rel, p1, p0[ok])
            near = d2 < 0.3 ** 2
            if near.sum() < 30:
                continue
            d = np.abs(np.sum(n0[ok][nn[near]] * (tr[near] - p0[ok][nn[near]]), axis=1))
            al.append((float(np.median(d)), float((d < 0.05).sum() / len(p1))))
        if al:
            a_ = np.array(al)
            m['align'] = dict(n=len(al), res_med=float(np.median(a_[:, 0])), res_p90=float(np.percentile(a_[:, 0], 90)), in5_med=float(np.median(a_[:, 1])), per=[x[0] for x in al])
        m['ms_med'], m['ms_p95'] = float(np.median(ms)), float(np.percentile(ms, 95))
        res['v'][v] = m
    return group, path, res


if __name__ == '__main__':
    d = Path(sys.argv[1]); d.mkdir(parents=True)
    out = []
    with Pool(int(sys.argv[2]) if len(sys.argv) > 2 else 2) as p:
        for g, path, r in p.imap(one, BAGS):
            out.append((g, path, r))
            print('\n==', g, path[-55:], 'scans', r['n_scans'], '%.0f s' % r['dur'], r['used'], flush=True)
            for v, m in r['v'].items():
                line = '  %-9s' % v
                if 'still' in m: line += ' 정지 %.0fs 표류 %.4f m/min vx std %.4f p99 %.4f |' % (m['still']['sec'], m['still']['drift_m_per_min'], m['still']['vx_std'], m['still']['vx_p99'])
                if 'rot' in m: line += ' 회전 n%d 비 %.3f(p10 %.3f p90 %.3f) |' % (m['rot']['n'], m['rot']['ratio_med'], m['rot']['ratio_p10'], m['rot']['ratio_p90'])
                if 'fwd' in m: line += ' 직진 n%d 비 %.3f(p10 %.3f) |' % (m['fwd']['n'], m['fwd']['ratio_med'], m['fwd']['ratio_p10'])
                if 'align' in m: line += ' 정합 n%d 중앙 %.4f p90 %.4f 안5cm %.3f' % (m['align']['n'], m['align']['res_med'], m['align']['res_p90'], m['align']['in5_med'])
                print(line, flush=True)
    json.dump(out, open(d / 'result.json', 'w'))
