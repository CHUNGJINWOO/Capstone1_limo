#!/usr/bin/env python3
"""[Claude-06] 후보 core 의 동일성: (1) full·icp 모드 = Claude-04 core 와 모든 출력 같음 (2) adaptive = 모사에 쓴 feed.py 의 A 정책과 같음.
사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일> <scen 폴더>"""
import importlib.util, math, pickle, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[2]


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


old = load('c04', REPO / 'experiments/d8_web_rmf_20261130_W8m4/ekf_20261201/cand/candidate/central/ekf_adapter_core.py')
new = load('c06', ROOT / 'cand/candidate/central/ekf_adapter_core.py')
sys.path.insert(0, str(ROOT / 'tools'))
import feed as F


def run(ev, adapter, policy=None):
    out, t0 = [], 1000.0
    for pub, st, kind, v in ev:
        ns, now, rx = int((t0 + st) * 1e9), int((t0 + pub) * 1e9), t0 + pub
        if kind == 'info':
            (policy.core if policy else adapter).scan(ns, None if not math.isfinite(v) else float(v))
        elif kind == 'wheel':
            out.append(('w', policy.on_wheel(ns, now, rx, float(v[0]), float(v[1])) if policy else adapter.wheel(ns, now, rx, float(v[0]), float(v[1]))))
        elif kind == 'imu':
            out.append(('m', (policy.core if policy else adapter).imu(ns, now, rx, float(v))))
        else:
            a = (ns, now, rx, float(v[0]), float(v[1]), float(v[2]))
            out.append(('i', policy.on_icp(*a) if policy else adapter.icp(*a)))
    return out


ok = True
for f in sorted(Path(sys.argv[1]).glob('*.pkl')):
    ev = pickle.load(open(f, 'rb'))['ev']
    for mode in ('full', 'icp'):
        a, b = run(ev, old.Adapter(mode)), run(ev, new.Adapter(mode))
        same = a == b
        ok &= same
        print('%-14s %-4s C04=C06 %s (%d 출력)' % (f.stem, mode, same, len(a)))
    p = F.Policy('A')
    a, ad = run(ev, None, p), new.Adapter('adaptive')
    b = run(ev, ad)
    diff = sum(x != y for x, y in zip(a, b))
    nflag = sum(1 for k, v in b if k == 'w' and v and v['var_vx'] == new.SLIP_WHEEL_VAR_VX)
    ok &= len(a) == len(b) and diff == 0
    print('%-14s adaptive = 모사 정책 A: 다른 출력 %d / %d, 바퀴 분산 확대 표본 %d' % (f.stem, diff, len(a), nflag))
print('RESULT', 'PASS' if ok else 'FAIL')
