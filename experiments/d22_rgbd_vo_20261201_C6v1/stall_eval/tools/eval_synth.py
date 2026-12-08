#!/usr/bin/env python3
"""[12-01] T4(합성 환경 → 저장소 점-점 추정기 → STALL 노드)와 T5(누락·불일치·시동 지연 각본). 실차 자료 아님.

사용(stall_eval 폴더, tools/netns.sh): tools/eval_synth.py <새 결과 폴더>
환경·광선 투사 = d11 tests/estimator/compare_synthetic.py (읽기 전용), 추정기 = capstone_ws 의 lidar_scan_matcher_odom_node (설치본 일치는 미확인).
seed 101~ : 앞선 분석(1~3)과 겹치지 않게.
"""
import importlib.util
import json
import math
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import harness as H  # noqa: E402

REPO = Path(__file__).resolve().parents[4]
WORLD = REPO / 'experiments/d11_integ_v6_20261130_K2r7/tests/estimator/compare_synthetic.py'
EST = REPO / 'capstone_ws/src/limo_capstone/limo_capstone/lidar_scan_matcher_odom_node.py'
ENVS = ('room', 'posts15', 'posts30', 'corridor', 'doors', 'clutter')
ALLV = list(H.VARIANTS)
_C = _M = None


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def winit():
    global _C, _M
    H.init_worker()
    sys.path.append(str(REPO / 'capstone_ws/src/limo_capstone'))      # compare_synthetic 이 limo_capstone 을 import 한다(r1 실패 원인)
    _C, _M = load('world', WORLD), load('est', EST)


def drive(env, plan, noise, seed):
    """plan = [(명령 v, 명령 wz, 실제 v, 실제 wz, 10 Hz 표본 수)]. 반환 [(k, 추정 x, y, scan, 명령 v, wz, 실제 v, wz)]"""
    from sensor_msgs.msg import LaserScan
    segs = _C.world(env)
    rng = np.random.default_rng(seed)
    node = _M.LidarScanMatcherOdomNode()
    out = []
    node.pub_odom.publish = lambda m: out.append((m.pose.pose.position.x, m.pose.pose.position.y))
    node.pub_lat.publish = lambda m: None
    meta = (float(_C.ANG[0]), float(_C.ANG[1] - _C.ANG[0]), 0.1, 12.0)
    pose, k, rows = np.zeros(3), 0, []
    for cv, cw, v, w, n in plan:
        for _ in range(n):
            s = LaserScan(angle_min=meta[0], angle_max=float(_C.ANG[-1]), angle_increment=meta[1], range_min=0.1, range_max=12.0)
            s.header.stamp.sec, s.header.stamp.nanosec = 100 + k // 10, (k % 10) * 100_000_000
            r = _C.cast(pose, segs) + rng.normal(0, noise, _C.ANG.size)
            r = np.where(np.isfinite(r) & (r < 12.0), r, 0.0)
            s.ranges = r.astype(float).tolist()
            node.on_scan(s)
            x, y = out[-1]
            rows.append((k, x, y, meta + (H.as_ranges(r),), cv, cw, v, w))
            pose = pose + 0.1 * np.array([v * math.cos(pose[2]), v * math.sin(pose[2]), w])
            k += 1
    node.destroy_node()
    return rows


def events(rows, rng, wheel_mode='true', warm=2.0):
    """정지 warm초(첫 scan 반복, 명령 0) 뒤 rows. wheel: 'true' 실제, 'cmd' 명령대로(헛돎), 'zero'. 자이로 = 실제 wz + 잡음 0.003."""
    ev = []
    k0, x0, y0, s0 = rows[0][:4]
    for i in range(int(warm * 10)):
        t = 100.0 + i * 0.1
        ev += [(t, 0, 'lid', (x0, y0)), (t, 0, 'scan', s0)]
        ev += [(t + j * 0.02, 0, 'wheel', (0.0, 0.0)) for j in range(5)] + [(t + j * 0.02, 0, 'imu', 0.0) for j in range(5)]
        ev += [(t + j * 0.05, 1, 'cmd', (0.0, 0.0)) for j in range(2)]
    for k, x, y, scan, cv, cw, v, w in rows:
        t = 100.0 + warm + k * 0.1
        wheel = (v, w) if wheel_mode == 'true' else (cv, cw) if wheel_mode == 'cmd' else (0.0, 0.0)
        ev += [(t, 0, 'lid', (x, y)), (t, 0, 'scan', scan)]
        ev += [(t + j * 0.02, 0, 'wheel', wheel) for j in range(5)]
        ev += [(t + j * 0.02, 0, 'imu', w + rng.normal(0, 0.003)) for j in range(5)]
        ev += [(t + j * 0.05, 1, 'cmd', (cv, cw)) for j in range(2)]
    ev.sort(key=lambda e: (e[0], e[1]))
    return ev


def plan(kind, v):
    if kind == 'straight':
        return [(v, 0.0, v, 0.0, 100)]
    if kind == 'arc':
        return [(v, 0.3, v, 0.3, 100)]
    return [(v, 0.0, v, 0.0, 40), (0.0, 0.0, 0.0, 0.0, 30), (v, 0.0, v, 0.0, 40)]


def t4_move(c):
    rows = drive(c['env'], plan(c['kind'], c['v']), c['noise'], c['seed'])
    ev = events(rows, np.random.default_rng(c['seed'] + 7))
    end = ev[-1][0]
    return {**c, 'res': {v: H.run_case(v, ev, end, 102.0) for v in ALLV}}


def t4_stall(c):
    """출발부터(start) 또는 3 s 이동 뒤(moving) 제자리. 명령은 계속 0.10."""
    v = 0.10
    pl = ([(v, 0.0, v, 0.0, 30)] if c['kind'] == 'moving' else []) + [(v, 0.0, 0.0, 0.0, 80)]
    rows = drive(c['env'], pl, c['noise'], c['seed'])
    onset = 102.0 + (3.0 if c['kind'] == 'moving' else 0.0)
    rng = np.random.default_rng(c['seed'] + 9)
    ev = events(rows, rng, 'cmd' if c['wheel'] == 'spin' else 'true')
    if c['wheel'] == 'stalled':
        ev = [(t, p, k, (0.0, 0.0) if k == 'wheel' and t >= onset else val) for t, p, k, val in ev]
    res = {vv: H.run_case(vv, ev, onset + 7.9, onset) for vv in ALLV}
    for r in res.values():
        r['delay'] = None if r['latch'] is None else r['latch'] - onset
    return {**c, 'res': res}


# ---------------------------------------------------------------- T5 각본(추정기 없음: 위치 = 실제 + 잡음 1 mm)
def script(name, T=8.0, cmd=(0.1, 0.0), actual=(0.1, 0.0), wheel='true', gyro='true', lid_gap=None, imu_gap=None, delay=0.0, cmd_fn=None, noise=0.001, seed=5):
    rng = np.random.default_rng(seed)
    ev, x = [], 0.0
    scan = (-1.0, 0.1, 0.1, 12.0, H.as_ranges([2.0] * 21))
    for i in range(int((2.0 + T) * 100)):
        t = 100.0 + i * 0.01
        tau = t - 102.0
        on = tau >= -1e-9
        c = (cmd_fn(tau) if cmd_fn else cmd) if on else (0.0, 0.0)
        moving = on and tau >= delay
        v, w = (actual[0], actual[1] if cmd_fn is None else c[1] * actual[1]) if moving else (0.0, 0.0)
        x += v * 0.01
        if i % 10 == 0 and not (lid_gap and lid_gap[0] <= tau < lid_gap[0] + lid_gap[1]):
            ev += [(t, 0, 'lid', (x + rng.normal(0, noise), rng.normal(0, noise))), (t, 0, 'scan', scan)]
        if i % 2 == 0:
            wh = (v, w) if wheel == 'true' else c if wheel == 'cmd' else (0.0, 0.0) if wheel == 'zero' else wheel
            ev.append((t, 0, 'wheel', wh if on else (0.0, 0.0)))
        if gyro != 'absent' and not (imu_gap and imu_gap[0] <= tau < imu_gap[0] + imu_gap[1]):
            g = w + rng.normal(0, 0.003) if gyro == 'true' else float(gyro) if on else 0.0
            ev.append((t, 0, 'imu', g))
        if i % 5 == 0:
            ev.append((t, 1, 'cmd', c))
    return name, ev, 100.0 + 2.0 + T - 0.05


def scripts():
    out = []
    fwd, rot = dict(cmd=(0.1, 0.0), actual=(0.1, 0.0)), dict(cmd=(0.0, 0.4), actual=(0.0, 0.4))
    stall_r = dict(cmd=(0.0, 0.4), actual=(0.0, 0.0), wheel='cmd')
    for g in (0.3, 0.5, 1.0):
        out.append(script('정상 직진, LiDAR odom 공백 %.1f s' % g, lid_gap=(3.0, g), **fwd))
    for g in (0.2, 0.3, 0.45, 0.5, 1.0):
        out.append(script('정상 제자리 회전, IMU 공백 %.2f s' % g, imu_gap=(3.0, g), **rot))
        out.append(script('정상 직진, IMU 공백 %.2f s' % g, imu_gap=(3.0, g), **fwd))
    out.append(script('정상 직진, IMU 없음', gyro='absent', **fwd))
    out.append(script('정상 회전, 자이로 0 고정(stamp 는 계속)', gyro=0.0, **rot))
    out.append(script('회전 걸림, 자이로가 명령값에 멈춤', gyro=0.4, **stall_r))
    out.append(script('회전 걸림(바퀴 헛돎)', **stall_r))
    out.append(script('회전 걸림(모터 멈춤)', cmd=(0.0, 0.4), actual=(0.0, 0.0), wheel='zero'))
    for per in (0.7, 1.0, 1.4, 2.0):
        out.append(script('회전 걸림, 명령 부호 %.1f s 마다 교대' % per, cmd_fn=lambda tau, p=per: (0.0, 0.4 if int(tau / p) % 2 == 0 else -0.4), actual=(0.0, 0.0), wheel='cmd'))
    out.append(script('회전 걸림, 명령 크기 0.19↔0.30 이 1 s 마다', cmd_fn=lambda tau: (0.0, 0.30 if int(tau) % 2 == 0 else 0.19), actual=(0.0, 0.0), wheel='cmd'))
    for ratio in (0.1, 0.25, 0.35, 0.5):
        out.append(script('부분 회전 %.0f %%' % (100 * ratio), cmd=(0.0, 0.4), actual=(0.0, 0.4 * ratio), wheel='cmd'))
    out.append(script('정상 직진, 바퀴 odom 0', wheel='zero', **fwd))
    out.append(script('명령 0, 바퀴만 회전', cmd=(0.0, 0.0), actual=(0.0, 0.0), wheel=(0.14, 0.0)))
    out.append(script('직진 걸림, 바퀴 0(모터 멈춤)', cmd=(0.1, 0.0), actual=(0.0, 0.0), wheel='zero'))
    out.append(script('저속 직진 명령 0.07(문턱 미만) 걸림', cmd=(0.07, 0.0), actual=(0.0, 0.0), wheel='zero'))
    for d in (0.5, 0.8, 1.0, 1.2):
        out.append(script('시동 지연 %.1f s 뒤 정상 직진 0.10' % d, delay=d, **fwd))
        out.append(script('시동 지연 %.1f s 뒤 정상 회전 0.4' % d, delay=d, **rot))
    for v in (0.075, 0.08):
        out.append(script('정상 직진 %.3f' % v, cmd=(v, 0.0), actual=(v, 0.0)))
    for r in (0.35, 0.4, 0.5):
        out.append(script('명령 %.3f 인데 실제 %.0f %% 속도(0.10)' % (0.1, 100 * r), cmd=(0.1, 0.0), actual=(0.1 * r, 0.0), wheel='cmd'))
    return out


def t5(item):
    name, ev, end = item
    res = {}
    for v in ('V0', 'V3', 'R', 'ALL'):
        r = H.run_case(v, ev, end, 102.0)
        res[v] = dict(latch=None if r['latch'] is None else round(r['latch'] - 102.0, 2), cause=r['cause'],
                      failsafe=None if r['failsafe'] is None else round(r['failsafe'] - 102.0, 2), why=r['fs_why'],
                      labels={k: round(x, 1) for k, x in r['labels'].items()}, armed=r['armed'])
    return name, res


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=False, exist_ok=False)
    moves = [dict(env=e, kind=k, v=v, noise=n, seed=s) for e in ENVS for k, v in (('straight', 0.08), ('straight', 0.14), ('arc', 0.10), ('pause', 0.10))
             for n in (0.002, 0.004, 0.008) for s in (101, 102, 103)]
    stalls = [dict(env=e, kind=k, wheel=w, noise=n, seed=s) for e in ENVS for k in ('start', 'moving') for w in ('spin', 'stalled')
              for n in (0.002, 0.004, 0.008) for s in (101, 102, 103, 104, 105)]
    items = scripts()
    ctx = mp.get_context('spawn')
    with ctx.Pool(8, initializer=winit) as pool:
        r5 = pool.map(t5, items, chunksize=1)
        (out / 't5.json').write_text(json.dumps(r5, ensure_ascii=False, indent=1))
        for n, r in r5:
            print(n, {v: ('래치 %.2f %s' % (x['latch'], x['cause']) if x['latch'] is not None else
                          'FS %.2f %s' % (x['failsafe'], x['why']) if x['failsafe'] is not None else '-') + ('' if x['armed'] else ' (미무장)')
                      for v, x in r.items()}, r['ALL']['labels'], flush=True)
        print('T5 끝', flush=True)
        for tag, fn, cases in (('t4_move', t4_move, moves), ('t4_stall', t4_stall, stalls)):
            rows = list(pool.imap_unordered(fn, cases, chunksize=2))
            (out / (tag + '.json')).write_text(json.dumps(rows))
            print(tag, '끝', len(rows), flush=True)


if __name__ == '__main__':
    main()
