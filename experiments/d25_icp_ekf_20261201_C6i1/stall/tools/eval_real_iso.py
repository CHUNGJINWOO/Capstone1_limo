#!/usr/bin/env python3
"""[12-01] 분리 평가(실차 기록): T1a·T1b·T2·T2m·T3 + 센서 공백 통계. PLAN_EVAL.md 참조. rosbag 읽기 전용.

사용(stall_eval 폴더, ROS source 뒤, 전용 netns): python3 -s -B tools/eval_real.py <새 결과 폴더>
"""
import bisect
import json
import math
import os
import subprocess
import time
import multiprocessing as mp
import pickle
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import harness as H  # noqa: E402

REPO = Path(__file__).resolve().parents[4]
SHA = Path(__file__).resolve().parents[1] / 'HELDOUT_SHA256.txt'
ESTIMATOR = REPO / 'capstone_ws/src/limo_capstone/limo_capstone/lidar_scan_matcher_odom_node.py'
GAP = 0.35
ONSET = 102.0


def short(p):
    for k in ('run_003', 'run_013', 'run_014', 'run_015', 'run_021', '20261119_run_001', 'auto_map_full', 'r2_locked', 'r3_locked',
              '181450_f5depth', 'base_recovery', 'joystick', 'h107', 'run003_diag'):
        if k in p:
            return ('11-19_run_001' if k == '20261119_run_001' else k)
    return p[-30:]


def read(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    # db3 파일을 직접 연다(11-19 auto_map_full 은 metadata.yaml 의 파일 이름이 실제와 다르다 — r1 실패 원인).
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in ('/odom', '/imu', '/odometry/lidar_odom', '/scan', '/cmd_vel_raw') if t in types]
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    d = {k: [] for k in ('wheel', 'imu', 'lid', 'scan', 'cmd')}
    off, recv = [], {k: [] for k in d}
    while r.has_next():
        name, raw, ts = r.read_next()
        m = deserialize_message(raw, cls[name])
        t = ts * 1e-9
        if name != '/cmd_vel_raw':
            h = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            off.append(t - h)
        if name == '/odom':
            d['wheel'].append((h, (m.twist.twist.linear.x, m.twist.twist.angular.z)))
            recv['wheel'].append(t)
        elif name == '/imu':
            d['imu'].append((h, m.angular_velocity.z))
            recv['imu'].append(t)
        elif name == '/odometry/lidar_odom':
            p, q = m.pose.pose.position, m.pose.pose.orientation
            d['lid'].append((h, (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))))
            recv['lid'].append(t)
        elif name == '/scan':
            d['scan'].append((h, (float(m.angle_min), float(m.angle_increment), float(m.range_min), float(m.range_max),
                                  np.asarray(m.ranges, np.float32))))
            recv['scan'].append(t)
        else:
            d['cmd'].append((t, (m.linear.x, m.angular.z)))
    shift = float(np.median(off)) if off else 0.0
    d['cmd'] = [(t - shift, v) for t, v in d['cmd']]
    for k in d:
        d[k].sort(key=lambda x: x[0])
    d['recv'] = {k: np.sort(v) for k, v in recv.items() if v}
    return d


def estimate(d):
    """lidar odom 이 없는 기록: 저장소의 점-점 추정기(현장 설치본과 같은지는 미확인)에 scan 을 넣어 만든다."""
    import importlib.util
    import rclpy
    from sensor_msgs.msg import LaserScan
    spec = importlib.util.spec_from_file_location('est', ESTIMATOR)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    rclpy.init()
    node = mod.LidarScanMatcherOdomNode()
    out = []
    node.pub_odom.publish = lambda m: out.append((m.pose.pose.position.x, m.pose.pose.position.y, 0.0))
    node.pub_lat.publish = lambda m: None
    lid = []
    for h, v in d['scan']:
        s = LaserScan(angle_min=v[0], angle_increment=v[1], range_min=v[2], range_max=v[3])
        s.angle_max = v[0] + v[1] * (len(v[4]) - 1)
        s.header.stamp.sec, s.header.stamp.nanosec = int(h), int((h % 1) * 1e9)
        s.ranges = H.as_ranges(v[4])
        n = len(out)
        node.on_scan(s)
        if len(out) > n:
            lid.append((h, out[-1]))
    node.destroy_node()
    rclpy.shutdown()
    return lid


# ---------------------------------------------------------------- 조각 고르기
def times(seq):
    return [x[0] for x in seq]


def cut(seq, t, a, b):
    return seq[bisect.bisect_left(t, a):bisect.bisect_left(t, b)]


def covered(t, a, b, gap=GAP):
    part = t[bisect.bisect_left(t, a):bisect.bisect_left(t, b)]
    return len(part) > 2 and part[0] - a <= gap and b - part[-1] <= gap and max(np.diff(part)) <= gap


def segments(d, length, kind, need=('lid', 'scan'), limit=40):
    T = {k: times(d[k]) for k in ('wheel', 'imu', 'lid', 'scan')}
    base = 'wheel' if d['wheel'] and kind != 'assumed' else 'lid'
    if not T[base]:
        return []
    out, a = [], T[base][0] + 0.5
    while a + length < T[base][-1]:
        b = a + length
        ok = all(covered(T[k], a, b) for k in need)
        if ok and kind != 'assumed':
            w = cut(d['wheel'], T['wheel'], a, b)
            ok = covered(T['wheel'], a, b) and (
                all(abs(v[0]) < 0.005 and abs(v[1]) < 0.01 for _, v in w) if kind == 'still' else all(abs(v[0]) >= 0.06 for _, v in w))
        if ok:
            out.append(a)
            a = b
        else:
            a += 0.5
    if len(out) > limit:
        out = [out[int(i)] for i in np.linspace(0, len(out) - 1, limit)]
    return out


def real_events(d, a, b, t0, dxy=(0.0, 0.0), kinds=('lid', 'scan', 'imu')):
    ev = []
    for kind in kinds:
        for h, v in cut(d[kind], times_cache(d, kind), a, b):
            if kind == 'lid':
                v = (v[0] + dxy[0], v[1] + dxy[1])
            ev.append((t0 + h - a, 0, kind, v))
    return ev


_TC = {}


def times_cache(d, kind):
    key = (id(d), kind)
    if key not in _TC:
        _TC[key] = times(d[kind])
    return _TC[key]


def injected(a, b, kind, value, hz):
    return [(t, 1 if kind == 'cmd' else 0, kind, value) for t in np.arange(a, b - 1e-9, 1.0 / hz)]


# ---------------------------------------------------------------- 사례
_DATA = None


def winit(cache):
    global _DATA
    H.init_worker()
    with open(cache, 'rb') as f:
        _DATA = pickle.load(f)


def case_events(c):
    d = _DATA[c['bag']]
    a = c['a']
    if c['test'] in ('T1a', 'T3'):
        cmd, wheel = ((0.14, 0.0), (0.14, 0.0)) if c['test'] == 'T1a' else ((0.0, c['wz']), (0.0, c['wz']))
        if c['wheel'] == 'stalled':
            wheel = (0.0, 0.0)
        ev = real_events(d, a, a + 10.0, 100.0)
        if c.get('noise'):                     # [d25] 위치 표본에 독립 가우스 잡음(감사 보고의 σ 8·12 mm 조건)
            rn = np.random.default_rng(int(a * 10) % (2 ** 31) + int(c['noise'] * 1e4))
            ev = [(t, p, k, (v[0] + rn.normal(0, c['noise']), v[1] + rn.normal(0, c['noise'])) + tuple(v[2:]) if k == 'lid' else v) for t, p, k, v in ev]
        ev += injected(100.0, ONSET, 'cmd', (0.0, 0.0), 20) + injected(ONSET, 110.0, 'cmd', cmd, 20)
        ev += injected(100.0, ONSET, 'wheel', (0.0, 0.0), 50) + injected(ONSET, 110.0, 'wheel', wheel, 50)
        onset, end = ONSET, 109.9
    else:  # T1b: 정지 2 s(첫 위치 반복) → 이동 3 s(실차) → 걸림 8 s(실차 정지 조각, 위치를 이어 붙임)
        m = _DATA[c['mbag']]
        ma = c['ma']
        first_lid = cut(m['lid'], times_cache(m, 'lid'), ma, ma + 3.0)
        first_scan = cut(m['scan'], times_cache(m, 'scan'), ma, ma + 3.0)[0][1]
        still_lid = cut(d['lid'], times_cache(d, 'lid'), a, a + 8.0)
        x0, y0 = first_lid[0][1][:2]
        ev = injected(100.0, 102.0, 'lid', (x0, y0), 10) + injected(100.0, 102.0, 'scan', first_scan, 10) + injected(100.0, 102.0, 'imu', 0.0, 50)
        ev += real_events(m, ma, ma + 3.0, 102.0)
        dx, dy = first_lid[-1][1][0] - still_lid[0][1][0], first_lid[-1][1][1] - still_lid[0][1][1]
        ev += real_events(d, a, a + 8.0, 105.0, (dx, dy))
        wheel = (0.14, 0.0) if c['wheel'] == 'spin' else (0.0, 0.0)
        ev += injected(100.0, 102.0, 'cmd', (0.0, 0.0), 20) + injected(102.0, 113.0, 'cmd', (0.14, 0.0), 20)
        ev += injected(100.0, 102.0, 'wheel', (0.0, 0.0), 50) + real_events(m, ma, ma + 3.0, 102.0, kinds=('wheel',))
        ev += injected(105.0, 113.0, 'wheel', wheel, 50)
        onset, end = 105.0, 112.9
    ev.sort(key=lambda e: (e[0], e[1]))
    return ev, onset, end


def do_case(c):
    ev, onset, end = case_events(c)
    res = {v: H.run_case(v, ev, end, onset) for v in c['variants']}
    for r in res.values():
        r['delay'] = None if r['latch'] is None else r['latch'] - onset
    return {**{k: v for k, v in c.items() if k != 'variants'}, 'res': res}


def ctx(d, t):
    """원래 시각 t 직전 1.5 s의 센서 상황."""
    out = {}
    for kind in ('lid', 'wheel', 'imu', 'cmd'):
        part = cut(d[kind], times_cache(d, kind), t - 1.5, t)
        if len(part) < 2:
            continue
        v = np.array([p[1] for p in part], float)
        if kind == 'lid':
            out['lidar_net_m'] = round(float(math.hypot(*(v[-1, :2] - v[0, :2]))), 3)
            out['lidar_yaw_rate'] = round(float(np.diff(np.unwrap(v[:, 2])).sum() / (part[-1][0] - part[0][0])), 3)
        elif kind == 'imu':
            out['gyro_z'] = round(float(v.mean()), 3)
        else:
            out[kind + '_vx'], out[kind + '_wz'] = (round(float(x), 3) for x in v.mean(0))
    return out


def do_stream(job):
    """T2/T2m: 기록 전체를 이어 재생. 래치·fail-safe 마다 적고, 3 s 뒤 새 노드(처음 1.5 s 명령 0)로 이어 간다."""
    bag, variant, mode = job
    d = _DATA[bag]
    ev = []
    for kind in ('lid', 'scan', 'imu', 'wheel'):
        ev += [(h, 0, kind, v[:2] if kind == 'lid' else v) for h, v in d[kind]]
    if mode == 'real':
        ev += [(h, 1, 'cmd', v) for h, v in d['cmd']]
    else:
        ev += [(h + 1e-4, 1, 'cmd', (v[0] if abs(v[0]) >= 0.02 else 0.0, v[1] if abs(v[1]) >= 0.05 else 0.0)) for h, v in d['wheel']]
    ev.sort(key=lambda e: (e[0], e[1]))
    T = [e[0] for e in ev]
    t_end = d['scan'][-1][0]
    start = d['scan'][0][0]
    events, expo = [], dict(fwd=0.0, rot=0.0, armed=0.0, labels={})
    while start < t_end - 3.0:
        rig = H.Rig(variant)
        mod = rig.mod
        bad = {mod.STATE_FAILSAFE_SENSOR_TIMEOUT, mod.STATE_FAILSAFE_ICP_DEGRADED}
        k = bisect.bisect_left(T, start)
        rig.t, cmd, cmd_t, stop = start, (0.0, 0.0), -1e9, None
        while rig.t <= t_end:
            while k < len(ev) and ev[k][0] <= rig.t + 1e-9:
                t, _, kind, v = ev[k]
                if kind == 'cmd':
                    if t < start + 1.5:
                        v = (0.0, 0.0)
                    cmd, cmd_t = v, t
                rig.feed(kind, v)
                k += 1
            rig.node.control_loop()
            st = rig.node.state
            if st in (mod.STATE_NORMAL, mod.STATE_STALL_PENDING):
                live = rig.t - cmd_t <= 0.25
                expo['armed'] += 0.02
                expo['fwd'] += 0.02 * (live and cmd[0] >= 0.075)
                expo['rot'] += 0.02 * (live and abs(cmd[1]) >= 0.2)
                a = getattr(rig.node, 'assessment', None)
                if a and live and (abs(cmd[0]) > 0.02 or abs(cmd[1]) > 0.05):
                    expo['labels'][a['label']] = expo['labels'].get(a['label'], 0.0) + 0.02
            if st == mod.STATE_STALL_LATCHED:
                stop = ('latch', rig.cause())
            elif st in bad:
                stop = ('failsafe', ','.join(rig.node.health_now['sensor']) if rig.node.health_now else '?')
            if stop:
                events.append(dict(type=stop[0], why=stop[1], t=round(rig.t - d['scan'][0][0], 2), **ctx(d, rig.t)))
                break
            rig.t += 0.02
        rig.close()
        if not stop:
            break
        start = rig.t + 3.0
    return dict(bag=bag, variant=variant, mode=mode, events=events, exposure=expo)


def gap_stats(d):
    out = {}
    for kind in ('imu', 'wheel', 'lid', 'scan'):
        if len(d[kind]) < 10:
            continue
        for src, t in (('stamp', np.array(times(d[kind]))), ('recv', d['recv'].get(kind))):
            if t is None:                     # 재생 추정기로 만든 lid 는 수신 시각이 없다
                continue
            g = np.diff(t)
            out['%s_%s' % (kind, src)] = dict(dur=round(float(t[-1] - t[0]), 1), over_038=int((g > 0.38).sum()),
                                              excess_s=round(float(np.sum(g[g > 0.38] - 0.38)), 2), max=round(float(g.max()), 3))
    c = d['cmd']
    if c:
        t = np.array(times(c))
        w = np.array([v[1] for _, v in c])
        s = np.where(np.abs(w) >= 0.2, np.sign(w), 0)
        runs, i = [], 0
        any_runs = []
        for mode, key in (('same', s), ('any', np.abs(s))):
            i = 0
            acc = runs if mode == 'same' else any_runs
            while i < len(t):
                j = i
                while j + 1 < len(t) and key[j + 1] == key[i] and t[j + 1] - t[j] <= 0.25:
                    j += 1
                if key[i] != 0:
                    acc.append(t[j] - t[i])
                i = j + 1
        r, a = np.array(runs), np.array(any_runs)
        out['rot_cmd'] = dict(total_s=round(float(a.sum()), 1), episodes_same_sign=len(r), eval_s_same_sign=round(float(np.sum(np.maximum(r - 1.5, 0))), 1) if len(r) else 0,
                              episodes_ge_1_5=int((r >= 1.5).sum()) if len(r) else 0, time_in_ge_1_5_s=round(float(r[r >= 1.5].sum()), 1) if len(r) else 0,
                              ignoring_sign_time_in_ge_1_5_s=round(float(a[a >= 1.5].sum()), 1) if len(a) else 0)
    return out


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=False, exist_ok=False)
    paths = [REPO / line.split()[1] for line in SHA.read_text().splitlines() if line and not line.startswith('#')]
    data, info = {}, {}
    for p in paths:
        name = short(str(p))
        d = read(p)
        src = 'recorded'
        if not d['lid'] and d['scan'] and d['wheel']:
            d['lid'] = estimate(d)
            src = 'replayed_estimator'
        data[name] = d
        info[name] = dict(lidar_odom=src if d['lid'] else 'none', n={k: len(d[k]) for k in ('wheel', 'imu', 'lid', 'scan', 'cmd')})
        print('읽음', name, info[name], flush=True)
    cache = out / 'cache.pkl'
    with cache.open('wb') as f:
        pickle.dump(data, f)
    stills, assumed, moving = {}, {}, []
    for name, d in data.items():
        if d['wheel'] and d['lid']:
            stills[name] = segments(d, 10.0, 'still')
            mv = segments(d, 3.0, 'moving', limit=60)
            moving += [(name, a) for a in mv]
            wm = [abs(v[0]) >= 0.02 or abs(v[1]) >= 0.05 for _, v in d['wheel']]
            info[name].update(still_segments=len(stills[name]), moving_3s_segments=len(mv), wheel_moving_s=round(float(np.sum(np.diff(times(d['wheel']))[np.array(wm[1:])].clip(0, 0.5))), 1))
        elif d['lid']:
            assumed[name] = segments(d, 10.0, 'assumed')
            info[name].update(assumed_segments=len(assumed[name]))
    for name, d in data.items():
        info[name]['gaps'] = gap_stats(d)
    (out / 'info.json').write_text(json.dumps(info, indent=1, ensure_ascii=False))
    for k, v in info.items():
        print(k, {a: b for a, b in v.items() if a != 'gaps'}, flush=True)
    allv = list(H.VARIANTS)
    cases = []
    for group, table in (('still', stills), ('assumed', assumed)):
        for name, segs in table.items():
            for a in segs:
                cases += [dict(test='T1a', group=group, bag=name, a=a, wheel=w, variants=allv) for w in ('spin', 'stalled')]
                cases += [dict(test='T1a', group=group, bag=name, a=a, wheel='spin', noise=sg, variants=allv) for sg in (0.008, 0.012)]
    rng = np.random.default_rng(1201)
    pool_s = [(name, a) for name, segs in stills.items() for a in segs]
    if moving and pool_s:
        for i in range(300):
            mbag, ma = moving[rng.integers(len(moving))]
            bag, a = pool_s[rng.integers(len(pool_s))]
            cases.append(dict(test='T1b', group='still', bag=bag, a=a, mbag=mbag, ma=ma, wheel=('spin', 'stalled')[i % 2], variants=allv))
    for name, segs in stills.items():
        d = data[name]
        if len(d['imu']) < 100:
            continue
        ok = [a for a in segs if covered(times(d['imu']), a, a + 10.0)]
        if len(ok) > 15:
            ok = [ok[int(i)] for i in np.linspace(0, len(ok) - 1, 15)]
        for a in ok:
            pass   # [d25] 회전 사례(T3)는 이번 후보가 바꾸지 않아 뺀다
        info[name]['imu_still_skipped_for_gap'] = len(segs) - len([a for a in segs if covered(times(d['imu']), a, a + 10.0)])
    (out / 'info.json').write_text(json.dumps(info, indent=1, ensure_ascii=False))
    streams = [(n, v, 'real') for n, d in data.items() if d['cmd'] and d['lid'] for v in allv]
    streams += [(n, v, 'manual') for n, d in data.items() if not d['cmd'] and d['wheel'] and d['lid'] and info[n].get('wheel_moving_s', 0) >= 10 for v in allv]
    print('사례', len(cases), '연속 재생', len(streams), flush=True)
    jobs = [dict(kind='stream', bag=n, variant=v, mode=m) for n, v, m in streams]
    jobs += [dict(kind='case', **{k: x for k, x in c.items() if k != 'variants'}, variant=v) for c in cases for v in c['variants']]
    for i, j in enumerate(jobs):
        j['id'] = i
    (out / 'jobs.json').write_text(json.dumps(jobs, default=float))
    print('작업', len(jobs), '(연속 재생', len(streams), ', 사례x변형', len(jobs) - len(streams), ')', flush=True)
    dispatch(out, jobs)


def worker(out, chunk_file):
    out = Path(out)
    ids = json.loads(Path(chunk_file).read_text())
    jobs = json.loads((out / 'jobs.json').read_text())
    winit(str(out / 'cache.pkl'))
    with open(chunk_file + '.prog', 'a') as prog, open(chunk_file + '.res', 'a') as res:
        for i in ids:
            j = jobs[i]
            prog.write('B %d\n' % i); prog.flush()
            if j['kind'] == 'stream':
                r = do_stream((j['bag'], j['variant'], j['mode']))
            else:
                c = {k: x for k, x in j.items() if k not in ('kind', 'id', 'variant')}
                r = do_case({**c, 'variants': [j['variant']]})
            res.write(json.dumps(dict(id=i, r=r), default=float) + '\n'); res.flush()
            prog.write('E %d\n' % i); prog.flush()
    os._exit(0)                              # rclpy 종료 절차를 밟지 않는다


def dispatch(out, jobs, nproc=3):
    work = out / 'chunks'
    work.mkdir()
    queue = [[j['id']] for j in jobs if j['kind'] == 'stream']
    rest = [j['id'] for j in jobs if j['kind'] == 'case']
    queue += [rest[k:k + 100] for k in range(0, len(rest), 100)]
    running, done, died, n = [], {}, [], 0
    if len(sys.argv) > 2:                    # 이어 돌리기: 중지한 이전 실행에서 끝난 작업의 결과를 그대로 쓴다(작업 목록이 같아야 한다)
        prior = Path(sys.argv[2])
        assert json.loads((prior / 'jobs.json').read_text()) == json.loads((out / 'jobs.json').read_text()), '작업 목록이 다르다'
        assert '작업 실패' not in Path(str(prior) + '.console').read_text(), '이전 실행의 실패 기록은 수동으로 합쳐야 한다'
        for rf in sorted((prior / 'chunks').glob('*.res')):
            for line in rf.read_text().split('\n'):
                if line.endswith('}'):
                    x = json.loads(line); done[x['id']] = x['r']
        queue = [q for q in ([i for i in c if i not in done] for c in queue) if q]
        (work / 'prior.res').write_text(''.join(json.dumps(dict(id=i, r=r)) + '\n' for i, r in sorted(done.items())))   # 다시 중지해도 이어지게
        print('이전 실행 %s에서 가져온 작업 %d' % (prior, len(done)), flush=True)
    while queue or running:
        while queue and len(running) < nproc:
            ids = queue.pop(0)
            f = work / ('c%05d.json' % n); n += 1
            f.write_text(json.dumps(ids))
            log = open(str(f) + '.log', 'w')
            p = subprocess.Popen([sys.executable, '-s', '-B', str(Path(__file__).resolve()), '--worker', str(out), str(f)], stdout=log, stderr=subprocess.STDOUT)
            running.append((p, f, ids, time.time()))
        time.sleep(0.5)
        for item in list(running):
            p, f, ids, t0 = item
            rc = p.poll()
            timeout = False
            if rc is None:
                if time.time() - t0 < 1200:
                    continue
                p.kill(); rc = p.wait(); timeout = True
            running.remove(item)
            got = set()
            rf = Path(str(f) + '.res')
            if rf.exists():
                for line in rf.read_text().split('\n'):
                    if line.endswith('}'):
                        x = json.loads(line); done[x['id']] = x['r']; got.add(x['id'])
            left = [i for i in ids if i not in got]
            if left:
                pf = Path(str(f) + '.prog')
                begun = [int(l.split()[1]) for l in pf.read_text().split('\n') if l.startswith('B ')] if pf.exists() else []
                cur = [i for i in begun if i not in got]
                bad = cur[-1:] if cur else left[:1]               # 죽은 작업(시작 전 사망이면 첫 작업)은 실패로 남기고 다시 돌리지 않는다
                for i in bad:
                    died.append(dict(jobs[i], rc=rc, timeout=timeout, chunk=f.name, begun=bool(cur)))
                    print('작업 실패', rc, 'timeout' if timeout else '', jobs[i], flush=True)
                again = [i for i in left if i not in bad]
                if again:
                    queue.insert(0, again)
            if n % 10 == 0 or not queue:
                print('진행: 완료 %d 실패 %d / %d' % (len(done), len(died), len(jobs)), flush=True)
    rows, streams = {}, []
    for j in jobs:
        if j['kind'] == 'stream':
            if j['id'] in done:
                streams.append(done[j['id']])
            continue
        key = tuple((k, j[k]) for k in sorted(j) if k not in ('id', 'variant', 'kind'))
        row = rows.setdefault(key, dict({k: x for k, x in key}, res={}, missing=[]))
        if j['id'] in done:
            row['res'].update(done[j['id']]['res'])
        else:
            row['missing'].append(j['variant'])
    with (out / 'cases.jsonl').open('x') as f:
        for r in rows.values():
            f.write(json.dumps(r) + '\n')
    (out / 'streams.json').write_text(json.dumps(streams, ensure_ascii=False))
    (out / 'died.json').write_text(json.dumps(died, ensure_ascii=False, indent=1))
    print('끝: 계획 %d, 완료 %d, 실패 %d, 미산출 %d' % (len(jobs), len(done), len(died), len(jobs) - len(done)), flush=True)


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] == '--worker':
        worker(sys.argv[2], sys.argv[3])
    else:
        main()
