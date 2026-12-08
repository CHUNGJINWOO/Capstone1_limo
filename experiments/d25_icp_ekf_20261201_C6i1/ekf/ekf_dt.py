"""Dual-Trust 후보의 오프라인 비교(합성 참값, 근사 필터). 합성 스캔→실제 ICP 식(base 또는 개선)→품질 지표→융합 정책.
정책: full(현 후보 E0) / adaptive(C06, A) / freq(바퀴 분산만 4.5e-3: 주파수 균형 단독) / dual(감사 보고의 4분면, 문턱은 실행 전 고정)
dual: c_ICP 높음 = 전방 정보(기존 forward_information) ≥ 0.01, 대응 비율 ≥ 0.70, 점-직선 잔차 p90 ≤ 0.04 m, |ICP wz − gyro| < 0.15 rad/s.
  불일치 = 0.6 s 평균 상대 슬립 s=(|바퀴|−|ICP|)/max(|바퀴|,0.05) > 0.30 이 2표본(바퀴 평균 ≥ 0.05).
  높음·일치: 바퀴 var 4.5e-3 / 높음·불일치: 바퀴 var = min(1, 9e-4·exp(10·(s−0.3))), 하한 4.5e-3 / 낮음·불일치: ICP var_vx 1.0, 바퀴 4.5e-3 /
  낮음이면 uncertain 표시. 낮음·(명령−바퀴 불일치 > 0.05) = 이중 의심 uncertain(감속·정지 명령은 내지 않는다: STALL·게이트와 독립).
사용(저장소 루트): python3 -s -B <이 파일> <새 폴더>"""
import json, math, sys
from collections import deque
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'icp')); sys.path.insert(0, str(HERE.parents[1] / 'd22_rgbd_vo_20261201_C6v1/ekf_slip/tools')); sys.path.insert(0, str(HERE))
import common as C, data, filt, icp_lib as L, synth

W = lambda lo, hi, v: (lambda t, tv: v if lo <= t < hi else tv)
drive = lambda v, lo=1, hi=15: (lambda t: (v if lo < t < hi else 0.0, 0, 0, 0))
halt = lambda v, tv: (lambda t: ((tv if 6 <= t < 11 else v) if 1 < t < 15 else 0.0, 0, 0, 0))   # 6~11 s 동안 참 속도만 tv
# 이름: (세계, 참 명령, 바퀴 vx(t, 참 vx), 옵션)
SC = {
    'room_normal': ('room', drive(0.14), None, {}),
    'room_low_speed': ('room', drive(0.08), None, {}),
    'room_spin': ('room', lambda t: (0, 0.45 if 1 < t < 15 else 0, 0, 0), None, {}),
    'room_spin_drift': ('room', synth.SCEN['room_spin_drift'][1], None, {}),
    'room_arc': ('room', synth.SCEN['room_arc'][1], None, {}),
    'room_stopgo': ('room', synth.SCEN['room_stopgo'][1], None, {}),
    'corr_normal': ('corridor', drive(0.14), None, {}),
    'doors_normal': ('corridor_doors', drive(0.14), None, {}),
    'longwall_normal': ('longwall', drive(0.14), None, {}),
    'room_slip_full': ('room', halt(0.14, 0.0), W(6, 11, 0.14), {}),
    'room_slip_fromstop': ('room', lambda t: (0, 0, 0, 0), W(4, 9, 0.14), {}),
    'room_slip50': ('room', halt(0.14, 0.07), W(6, 11, 0.14), {}),
    'room_slip30': ('room', halt(0.14, 0.098), W(6, 11, 0.14), {}),
    'room_slip_fast': ('room', lambda t: (0, 0, 0, 0), W(4, 9, 0.35), {}),
    'corr_slip_full': ('corridor', halt(0.14, 0.0), W(6, 11, 0.14), {}),
    'doors_slip_full': ('corridor_doors', halt(0.14, 0.0), W(6, 11, 0.14), {}),
    'lidar_person_alongside': ('room', drive(0.14, 1, 13), None, {'person': 'along'}),
    'lidar_dropout70': ('room', drive(0.14), None, {'drop_window': (6, 11, 0.93)}),
    'lidar_bigblock': ('room', drive(0.14), None, {'block': (6, 11)}),
}


def generate(name, seed):
    wname, cmd, wheel, opt = SC[name]
    synth.SCEN['_x'] = (wname, cmd, 17, {k: v for k, v in opt.items() if k == 'person'})
    scans, truth, imu = synth.generate('_x', seed)
    rng = np.random.default_rng(5000 + seed)
    for s in scans:
        t = s.t - 100.0
        if 'drop_window' in opt and opt['drop_window'][0] <= t < opt['drop_window'][1]:
            s.ranges[rng.random(len(s.ranges)) < opt['drop_window'][2]] = np.inf
        if 'block' in opt and opt['block'][0] <= t < opt['block'][1]:      # 가까이 있는 큰 물체가 로봇과 반대로 움직임: 시야의 대부분
            k = t - opt['block'][0]
            ang = synth.ANG
            sel = (ang > -1.4) & (ang < 1.4)
            wall = 0.8 + 0.10 * k                                    # 앞쪽 평면이 0.10 m/s로 멀어진다(참 이동과 모순)
            r = wall / np.maximum(np.cos(ang), 0.1) + rng.normal(0, 0.006, len(ang))
            s.ranges[sel] = r[sel].astype(np.float32)
    tt, P, V, _ = synth.integrate(cmd, 17)
    wt = np.arange(0, 17, 0.02)
    tv = np.interp(wt, tt, V)
    wv = np.array([tv_ if wheel is None else wheel(t, tv_) for t, tv_ in zip(wt, tv)])
    wn = wv + np.where(np.abs(wv) > 0, rng.normal(0, 0.008, len(wt)), 0.0)
    cmdv = wv.copy()                                                  # 명령 = 바퀴가 따르는 값(모터는 정상)
    return scans, truth, imu, np.column_stack((100 + wt, wn, cmdv)), (tt, P, V)


def run_icp(scans, imu, kind):
    o = L.Odom(**L.VARIANTS[kind], with_quality=True)
    out = []; prev = None
    for s in scans:
        dg = data.gyro_between(imu, prev, s.t) if (prev is not None and L.VARIANTS[kind].get('gyro')) else None
        r = o.step(s.t, s, dg)
        if r is None:                    # 점이 20개 미만이면 실제 노드도 아무것도 내지 않는다
            continue
        prev = s.t
        r['info'] = C.core.forward_information(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
        out.append(r)
    return out


def fuse(policy, icp, imu, wheel):
    ev = [(w[0], 0, 'w', (w[1], w[2])) for w in wheel] + [(a, 1, 'g', b) for a, b in imu if 100 <= a < 117] + [(r['t'], 2, 'i', r) for r in icp]
    f = filt.Filt(); rec = []
    W_, I_, G_ = deque(), deque(), deque()
    flag, up, dn, wvar, low = False, 0, 0, None, False
    unc = []
    base_w = 9e-4 if policy in ('full', 'adaptive') else 4.5e-3
    wvar = base_w
    for t, _, kind, v in sorted(ev, key=lambda e: (e[0], e[1])):
        if kind == 'w':
            W_.append((t, v[0], v[1]))
            while t - W_[0][0] > 2: W_.popleft()
            f.update(t, [3, 4], [v[0], 0.0], [wvar, 1e-4])
        elif kind == 'g':
            G_.append((t, v))
            while t - G_[0][0] > 2: G_.popleft()
            f.update(t, [5], [v], [4e-4])
        else:
            r = v
            info = r['info']; degen = info is not None and info < C.core.LOW_FORWARD_INFO
            var_vx = 1.0 if degen else 2.5e-3
            I_.append((t, r['vx']))
            while t - I_[0][0] > 2: I_.popleft()
            ws = [x for a, x, _ in W_ if t - 0.6 < a <= t + 0.02]; is_ = [x for a, x in I_ if t - 0.6 < a <= t + 1e-6]
            have = len(ws) >= 5 and len(is_) >= 4
            mw = abs(np.mean(ws)) if ws else 0.0; mi = abs(np.mean(is_)) if is_ else 0.0
            gate = None
            if policy == 'full':
                gate = 5.0
            elif policy == 'freq':
                gate = 5.0
            elif policy == 'adaptive':
                if degen: flag, up, dn = False, 0, 0
                elif have:
                    use = mw >= 0.05 and mw - mi > 0.08
                    up, dn = (up + 1, 0) if use else (0, dn + 1)
                    flag = True if (not flag and up >= 2) else False if (flag and dn >= 2) else flag
                wvar = 1.0 if flag else base_w
            else:
                q = r['q']
                g = [x for a, x in G_ if t - 0.15 < a <= t]
                low = degen or q is None or q['ratio'] < 0.70 or q['res_p90'] > 0.04 or (bool(g) and abs(r['raw'][2] - np.mean(g)) > 0.15) if 'raw' in r else degen
                s_ = (mw - mi) / max(mw, 0.05)
                if have:
                    use = mw >= 0.05 and s_ > 0.30
                    up, dn = (up + 1, 0) if use else (0, dn + 1)
                    flag = True if (not flag and up >= 2) else False if (flag and dn >= 2) else flag
                wvar = base_w
                if not low and flag:
                    wvar = float(np.clip(9e-4 * math.exp(10 * max(0.0, s_ - 0.3)), base_w, 1.0))
                if low and (flag or degen):
                    var_vx = 1.0
                cm = np.mean([c for a, _, c in W_ if t - 0.6 < a <= t]) if W_ else 0.0
                unc.append((t - 100, bool(low and (flag or mw >= 0.05 or abs(cm - mw) > 0.05)), bool(flag), bool(low)))
            f.update(t, [3, 5], [r['vx'], r['wz']], [var_vx, 3.6e-3], gate=gate)
        rec.append((t - 100, f.s[0], f.s[1], f.s[2], f.s[3]))
    return np.array(rec), unc


def main():
    d = Path(sys.argv[1]); d.mkdir(parents=True)
    res = {}
    for name in SC:
        for seed in range(5):
            scans, truth, imu, wheel, (tt, P, V) = generate(name, seed)
            for kind in ('base', 'combo', 'p2l'):
                icp = run_icp(scans, imu, kind)
                true_len = float(np.trapz(np.abs(V[(tt < 17)]), tt[tt < 17]))
                for pol in ('full', 'adaptive', 'freq', 'dual'):
                    rec, unc = fuse(pol, icp, imu, wheel)
                    flen = float(np.sum(rec[1:, 4] * np.diff(rec[:, 0])))
                    ex, ey = np.interp(16.9, tt, P[:, 0]), np.interp(16.9, tt, P[:, 1])
                    m = dict(true_len=true_len, est_len=flen, len_err=flen - true_len, end_err=float(math.hypot(rec[-1, 1] - ex, rec[-1, 2] - ey)))
                    if unc:
                        u = np.array(unc, float)
                        m.update(unc_frac=float(u[:, 1].mean()), flag_frac=float(u[:, 2].mean()), low_frac=float(u[:, 3].mean()),
                                 unc_onsets=int(np.sum((u[1:, 1] == 1) & (u[:-1, 1] == 0))))
                    res.setdefault(name, {}).setdefault(kind, {}).setdefault(pol, []).append(m)
        print('\n== %s (참 전진 %.3f m) — seed 5 중앙값: 전진 길이 오차[m] / 끝 위치 오차[m]' % (name, res[name]['base']['full'][0]['true_len']), flush=True)
        for kind in ('base', 'p2l', 'combo'):
            line = '  ICP %-6s' % kind
            for pol in ('full', 'adaptive', 'freq', 'dual'):
                a = res[name][kind][pol]
                line += ' | %s %+.3f/%.3f' % (pol, np.median([m['len_err'] for m in a]), np.median([m['end_err'] for m in a]))
            a = res[name][kind]['dual']
            line += ' | unc %.0f%% flag %.0f%% low %.0f%% onset %.1f' % tuple([100 * np.median([m[k] for m in a]) for k in ('unc_frac', 'flag_frac', 'low_frac')] + [np.median([m['unc_onsets'] for m in a])])
            print(line, flush=True)
    json.dump(res, open(d / 'result.json', 'w'))


if __name__ == '__main__':
    main()
