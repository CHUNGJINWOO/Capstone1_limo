#!/usr/bin/env python3
"""[Claude-06] ICP 튐 차단 후보. G1 물리 한계: 프레임 속력 > 0.35 m/s 또는 |wz| > 1.2 rad/s (LIMO 명령 상한 0.2 m/s·0.6 rad/s의 약 1.75~2배).
G12: G1 + 정합 품질(점-직선 잔차 p90 > 0.08 m 또는 대응 비율 < 0.6). 거절하면 그 프레임은 '측정 없음'(출력 안 함), 자세는 그대로,
키프레임을 현재 스캔으로 바꾼다. 바퀴 값은 쓰지 않는다(STALL의 독립성). 문턱은 진단(jump_diag_r1)을 본 뒤 정했다 → 개발 기록 선택값, 분리 기록은 확인용.
사용(저장소 루트): python3 -s -B <이 파일> <새 결과.json>"""
import json, math, sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, 'experiments/d25_icp_ekf_20261201_C6i1/icp'); sys.path.insert(0, 'experiments/d22_rgbd_vo_20261201_C6v1/ekf_slip/tools')
import data, icp_lib as L, eval_real as E, synth

V_MAX, W_MAX, RES_MAX, RATIO_MIN = 0.35, 1.2, 0.08, 0.6
V_DIVERGE = 1.0          # 이보다 큰 한 프레임 이동은 발산으로 보고 G1처럼 자세를 고정하고 키프레임을 바꾼다
FWD_UNOBS = 0.30         # 전방 관측 불가 표시 문턱(합성 방 정상의 2 % 값, quality_r1)


class Gated(L.Odom):
    def __init__(self, gate, **kw):
        super().__init__(with_quality=True, **kw); self.gate = gate; self.rejects = 0

    def step(self, t, scan, dg=None):
        save = (self.kf, self.kf_n, self.T_okf.copy(), self.T_kfc.copy(), self.T.copy(), getattr(self, 'T_prev', np.eye(3)).copy(), self.prev, list(self.v), self.prev_t)
        r = super().step(t, scan, dg)
        if r is None or self.gate is None or 'dt' not in r or not 0.005 < r['dt'] <= 0.5:
            return r
        sp, w = math.hypot(r['dx'], r['dy']) / r['dt'], abs(r['da']) / r['dt']
        q = r['q'] or {}
        bad = sp > V_MAX or w > W_MAX or (self.gate == 'G12' and (q.get('res_p90', 1.0) > RES_MAX or q.get('ratio', 0.0) < RATIO_MIN))
        if not bad:
            return r
        self.rejects += 1
        if self.gate == 'G1k' and sp <= V_DIVERGE:       # 상태는 유지(다음 정합에 보정이 이어진다), 이 프레임의 속도만 '측정 없음'
            return dict(r, invalid=True)
        kf, kfn, tok, tkc, T, tp, prev, v, pt = save
        pts = L.base_points(self.node, scan)
        self.kf, self.kf_n = pts, L.normals(pts)
        self.T = T.copy(); self.T_prev = T.copy(); self.T_okf = T.copy(); self.T_kfc = np.eye(3)
        self.v, self.prev, self.prev_t = v, prev, t
        return dict(r, invalid=True, dx=0.0, dy=0.0, da=0.0)


VS = {'base+G1k': dict(gate='G1k'), 'p2l+G1k': dict(gate='G1k', matcher='p2l')}


def run(scans, imu, odom, v):
    o = Gated(**VS[v]); T = []; ok = []; sp = []; vx = []; prev = None; unobs = []
    for k, s in enumerate(scans):
        r = o.step(s.t, s)
        if r is None or k == 0:
            T.append(T[-1] if T else np.eye(3)); ok.append(False); sp.append(0.0); vx.append(0.0); continue
        unobs.append(bool(r.get('q') and r['q']['fwd_se2'] < FWD_UNOBS))
        T.append(o.T.copy()); good = not r.get('invalid') and 0.005 < r.get('dt', 0) <= 0.5
        ok.append(good); sp.append(math.hypot(r['dx'], r['dy']) / r['dt'] if good else 0.0); vx.append(r['vx'] if good else np.nan)
    run.unobs = float(np.mean(unobs)) if unobs else 0.0
    return T, np.array(ok), np.array(sp), np.array(vx)


def main():
    out = Path(sys.argv[1]); assert not out.exists(); res = {'real': {}, 'synth': {}}
    for group, path in E.BAGS:
        if group == 'still':
            continue
        scans, imu, odom, _ = data.load(path)
        t = np.array([s.t for s in scans])
        mv = odom[(np.abs(odom[:, 1]) > 0.02) | (np.abs(odom[:, 2]) > 0.05), 0]
        i, j = np.searchsorted(t, (mv[0] - 20, mv[-1] + 20)); scans = scans[i:min(j, i + 4500)]; t = t[i:min(j, i + 4500)]
        for v in VS:
            T, ok, sp, vx = run(scans, imu, odom, v)
            inv = ~ok; inv[0] = False
            runs = []; c = 0
            for b in inv:
                if b: c += 1
                elif c: runs.append(c); c = 0
            al = []
            for k in range(0, len(scans) - 20, 10):
                if not ok[k + 1:k + 21].all() or t[k + 20] - t[k] > 2.5:
                    continue
                al.append((k, T[k], T[k + 20]))
            still = []
            for k, s in enumerate(scans):
                a, b = np.searchsorted(odom[:, 0], (s.t - 0.5, s.t + 0.5))
                if b > a and ok[k] and np.abs(odom[a:b, 1]).max() < 0.003 and np.abs(odom[a:b, 2]).max() < 0.01:
                    still.append(vx[k])
            res['real'].setdefault(v, []).append(dict(group=group, bag=path[-40:], frames=len(scans), invalid=int(inv.sum()), runs_ge4=sum(r >= 4 for r in runs),
                longest=max(runs, default=0), over05=int((sp > 0.5).sum()), over035=int((sp > 0.35).sum()), vmax=float(sp.max()),
                still_n=len(still), still_over025=int(np.sum(np.abs(still) >= 0.025)), segs=len(al), unobs=run.unobs))
        print(path[-40:], 'done', flush=True)
    for name in ('room_straight', 'room_spin', 'room_arc', 'room_spin_drift', 'room_stopgo', 'corr_doors', 'room_person_alongside', 'room_spin_drop40'):
        for seed in range(3):
            sc, truth, imu = synth.generate(name, seed)
            for v in VS:
                T, ok, sp, vx = run(sc, imu, np.zeros((0, 3)), v)
                x, y, a = L.se2(T[-1])
                res['synth'].setdefault(v, []).append(dict(name=name, invalid=int((~ok[1:]).sum()), end=float(math.hypot(x - truth[-1, 0], y - truth[-1, 1]))))
    out.write_text(json.dumps(res))
    for g in ('dev', 'held'):
        print('\n== 실기록', g)
        for v in VS:
            a = [r for r in res['real'][v] if r['group'] == g]
            n = sum(r['frames'] for r in a)
            print('  %-9s 프레임 %d | 거절 %.2f%% | 연속 4프레임(0.4 s) 이상 %d회, 최장 %d | 통과한 >0.5 %d, >0.35 %d, 최대 %.2f | 바퀴 정지 중 |vx|≥0.025 %.1f%%' % (
                v, n, 100 * sum(r['invalid'] for r in a) / n, sum(r['runs_ge4'] for r in a), max(r['longest'] for r in a), sum(r['over05'] for r in a),
                sum(r['over035'] for r in a), max(r['vmax'] for r in a), 100 * sum(r['still_over025'] for r in a) / max(1, sum(r['still_n'] for r in a))))
    print('\n== 합성(참값) 끝 위치 오차 중앙 [m] / 거절 프레임 합')
    for v in VS:
        print('  관측 불가(전방) 표시 비율(기록별):', v, [(r['bag'][-22:], round(100 * r['unobs'], 1)) for r in res['real'][v]])
    for name in ('room_straight', 'room_spin', 'room_arc', 'room_spin_drift', 'room_stopgo', 'corr_doors', 'room_person_alongside', 'room_spin_drop40'):
        line = '  %-22s' % name
        for v in VS:
            a = [r for r in res['synth'][v] if r['name'] == name]
            line += ' | %s %.3f/%d' % (v, np.median([r['end'] for r in a]), sum(r['invalid'] for r in a))
        print(line)


main()
