"""실기록의 속도 튐: 프레임 상대 이동 속력(필터 전)이 0.25 m/s(명령 상한 0.14의 거의 2배)를 넘는 프레임 수와 그때의 품질.
추가 변형 p2l_guard(결과를 본 뒤 만든 탐색용): 병진 정보행렬의 고유방향 중 대응 1개당 값이 0.05 미만인 방향은 초기값에서 움직이지 않는다.
사용(저장소 루트): python3 -s -B <이 파일> <새 결과.txt> <프로세스 수>"""
import math, sys
from multiprocessing import Pool
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, 'experiments/d22_rgbd_vo_20261201_C6v1/ekf_slip/tools'); sys.path.insert(0, str(Path(__file__).parent))
import common as C, data, icp_lib as L, eval_real as E

GUARD = 0.05


def icp_p2l_guard(src, dst, nrm, init):
    T = init.copy(); inl = 0
    ok = np.isfinite(nrm[:, 0]); dn, nr = dst[ok], nrm[ok]
    if len(dn) < 12:
        return T, 0
    for _ in range(L.MAX_IT):
        tr, nn, d2 = L.correspond(T, src, dn)
        inl = int((d2 < L.MAX_D ** 2).sum()); keep = L.trim(d2)
        if keep is None:
            break
        p, q, m = tr[keep], dn[nn[keep]], nr[nn[keep]]
        r = np.sum(m * (p - q), axis=1)
        c = T[:2, 2]; rel = p - c                         # 차체 원점 기준 회전(결합 감소)
        J = np.column_stack((m[:, 0], m[:, 1], rel[:, 0] * m[:, 1] - rel[:, 1] * m[:, 0]))
        w, v = np.linalg.eigh(J[:, :2].T @ J[:, :2] / len(keep))
        B = [np.array([v[0, i], v[1, i], 0.0]) for i in range(2) if w[i] >= GUARD] + [np.array([0.0, 0.0, 1.0])]
        B = np.column_stack(B)
        Jr = J @ B
        d = B @ (-np.linalg.solve(Jr.T @ Jr + L.DAMP * np.eye(B.shape[1]), Jr.T @ r))
        a = d[2]; Rd = L.T_of(0, 0, a)
        D = Rd.copy(); D[:2, 2] = c + d[:2] - Rd[:2, :2] @ c
        T = D @ T
        if math.hypot(d[0], d[1]) + abs(a) < 1e-4:
            break
    return T, inl


class Guard(L.Odom):
    def step(self, t, scan, dg=None):
        orig = L.icp_p2l
        L.icp_p2l = icp_p2l_guard
        try:
            return super().step(t, scan, dg)
        finally:
            L.icp_p2l = orig


VS = {'base': lambda: L.Odom(), 'gyro': lambda: L.Odom(gyro=True), 'p2l': lambda: L.Odom(matcher='p2l'), 'combo': lambda: L.Odom(matcher='p2lh', gyro=True),
      'p2l_guard': lambda: Guard(matcher='p2l'), 'p2l_guard_gyro': lambda: Guard(matcher='p2l', gyro=True)}


def one(job):
    group, path = job
    scans, imu, odom, _ = data.load(path)
    t = np.array([s.t for s in scans])
    if group != 'still' and len(odom):
        mv = odom[(np.abs(odom[:, 1]) > 0.02) | (np.abs(odom[:, 2]) > 0.05), 0]
        i, j = np.searchsorted(t, (mv[0] - 20, mv[-1] + 20)); scans, t = scans[i:min(j, i + 4500)], t[i:min(j, i + 4500)]
    else:
        scans, t = scans[:1500], t[:1500]
    dg = [None] + [data.gyro_between(imu, a, b) for a, b in zip(t, t[1:])]
    out = {}
    for v, make in VS.items():
        o = make(); sp = []; fx = 0.0; yawsum = []; still_v = []; vx = []; T = []
        for k, s in enumerate(scans):
            r = o.step(s.t, s, dg[k] if o.gyro else None)
            if r is None or k == 0:
                T.append(T[-1] if T else np.eye(3)); continue
            T.append(L.T_of(r['x'], r['y'], r['yaw']))
            if 0.005 < r['dt'] <= 0.5:
                sp.append(math.hypot(r['dx'], r['dy']) / r['dt'])
                i_, j_ = np.searchsorted(odom[:, 0], (s.t - 0.5, s.t + 0.5)) if len(odom) else (0, 0)
                if j_ > i_ and np.abs(odom[i_:j_, 1]).max() < 0.003 and np.abs(odom[i_:j_, 2]).max() < 0.01:
                    still_v.append(r['vx'])
        sp = np.array(sp)
        al = []
        for k in range(0, len(scans) - 20, 10):
            if t[k + 20] - t[k] > 2.5:
                continue
            rel = np.linalg.inv(T[k]) @ T[k + 20]
            if math.hypot(rel[0, 2], rel[1, 2]) < 0.03 and abs(math.atan2(rel[1, 0], rel[0, 0])) < 0.05:
                continue
            p0 = L.base_points(SimpleNamespace(laser_x_offset=0.103), scans[k]); p1 = L.base_points(SimpleNamespace(laser_x_offset=0.103), scans[k + 20])
            if len(p0) < 40 or len(p1) < 40:
                continue
            n0 = L.normals(p0); ok = np.isfinite(n0[:, 0])
            tr, nn, d2 = L.correspond(rel, p1, p0[ok]); near = d2 < 0.09
            if near.sum() >= 30:
                al.append(np.median(np.abs(np.sum(n0[ok][nn[near]] * (tr[near] - p0[ok][nn[near]]), axis=1))))
        sv = np.array(still_v) if still_v else np.array([np.nan])
        out[v] = dict(n=len(sp), jump025=int((sp > 0.25).sum()), jump05=int((sp > 0.5).sum()), vmax=float(sp.max()),
                      still_n=len(still_v), still_std=float(np.nanstd(sv)), still_p99=float(np.nanpercentile(np.abs(sv), 99)),
                      still_over025=float(np.mean(np.abs(sv) >= 0.025)), align=float(np.median(al)) if al else None)
    return group, path, out


if __name__ == '__main__':
    out = Path(sys.argv[1]); assert not out.exists()
    lines = []
    tot = {}
    with Pool(int(sys.argv[2])) as p:
        for g, path, r in p.imap(one, E.BAGS):
            lines.append('== %s %s' % (g, path[-55:])); print(lines[-1], flush=True)
            for v, m in r.items():
                lines.append('  %-15s 프레임 %d, >0.25 m/s %d, >0.5 %d, 최대 %.2f | 바퀴 정지 중 vx std %.4f p99 %.4f ≥0.025 %.1f%% (n=%d) | 이동 중 정합 중앙 %s' % (
                    v, m['n'], m['jump025'], m['jump05'], m['vmax'], m['still_std'], m['still_p99'], 100 * m['still_over025'], m['still_n'], '-' if m['align'] is None else '%.4f' % m['align']))
                print(lines[-1], flush=True)
                a = tot.setdefault((g, v), [0, 0, 0, 0.0, 0])
                a[0] += m['n']; a[1] += m['jump025']; a[2] += m['jump05']
                if m['still_n']:
                    a[3] += m['still_over025'] * m['still_n']; a[4] += m['still_n']
    lines.append('## 합계(그룹별)')
    for (g, v), a in tot.items():
        lines.append('  %-5s %-15s >0.25 %d / %d, >0.5 %d, 정지 중 |vx|≥0.025 %.2f%%' % (g, v, a[1], a[0], a[2], 100 * a[3] / max(1, a[4])))
    out.write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines[-19:]))
