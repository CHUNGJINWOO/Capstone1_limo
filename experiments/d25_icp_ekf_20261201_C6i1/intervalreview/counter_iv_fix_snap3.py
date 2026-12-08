#!/usr/bin/env python3
"""[Claude-06] interval_drift 반례. snap/(d26 사본, 해시 ../SNAP_SHA256.txt)만 import. 모형 시계·ROS 없음.
AUDIT = 감사 §6.1 글자 그대로(구간에 drift만 더함, 조정 추적 없음). IMPL = d26 IntervalDriftMonitor(벽−raw 추적).
사용: python3 -s -B counter_iv.py"""
import random, sys
from pathlib import Path
SNAP = Path(__file__).resolve().parent / 'snap3'
sys.path.insert(0, str(SNAP))
import importlib.util
spec = importlib.util.spec_from_file_location('test_filters', SNAP / 'test_filters.py')
T = importlib.util.module_from_spec(spec); sys.modules['test_filters'] = T; spec.loader.exec_module(T)
for m in ('filters', 'sync_monitor'):                       # test_filters가 d26 경로를 앞에 넣었을 수 있으므로 사본인지 확인
    sys.modules.pop(m, None)
sys.path.insert(0, str(SNAP))
import filters, sync_monitor
assert Path(filters.__file__).parent == SNAP, filters.__file__
T.MONITORS, T.SyncConfig = filters.MONITORS, sync_monitor.SyncConfig
from filters import IntervalDriftMonitor, Sample
from sync_monitor import SyncConfig
World, MS, S = T.World, T.MS, T.S


class Audit(IntervalDriftMonitor):
    """감사 식: raw 시각·조정량을 쓰지 않고 모든 표본의 shift=0."""
    def _store(self, p, reply, now_mono_ns):
        self.samples.append(Sample(p.seq, p.t4_c_mono_ns, p.offset_ns, p.asymmetry_bound_ns, 0, 0))

    def __init__(self, *a, **k):
        k['central_adj_fn'] = lambda: 0
        super().__init__(*a, **k)


def mk(kind):
    if kind == 'AUDIT':
        w = World('interval_drift', monitor_cls=Audit, config_cls=SyncConfig)
    else:
        w = World({'latest': 'latest', 'IMPL': 'interval_drift'}[kind], monitor_cls=filters.MONITORS[{'latest': 'latest', 'IMPL': 'interval_drift'}[kind]], config_cls=SyncConfig)
    w.theta = 0
    return w


def run(name, script, kinds=('latest', 'AUDIT', 'IMPL')):
    """script(w, cycle) 안에서 cycle(**kw)을 부른다. 참 |오차|>20 ms인데 ok인 판정 = 거짓 통과."""
    for k in kinds:
        w = mk(k); rec = []
        def cyc(**kw):
            d = w.cycle(**kw); rec.append((w.t, w.theta - w.c_adj, d)); return d
        script(w, cyc)
        bad = [(t, th, d) for t, th, d in rec if d.ok and abs(th) > 20 * MS]
        under = [(t, th, d) for t, th, d in rec if d.ok and abs(th) > d.worst_abs_error_ns + 50_000]
        dur = (bad[-1][0] - bad[0][0]) / S if bad else 0.0
        print('[%s] %-6s 판정 %d: ok %d, 거짓 통과(참 |θ|>20) %d개/%.1f s, 보고 상한<참값 %d개, 최대 참|θ| %.1f ms, 마지막 %s, 래치 %s' % (
            name, k, len(rec), sum(d.ok for *_, d in rec), len(bad), dur, len(under),
            max(abs(th) for _, th, _ in rec) / MS, rec[-1][2].reason, w.m.latched_fault), flush=True)


def fast(c, n=30):
    for _ in range(n):
        c(up_ms=2, down_ms=2)


def slow_after(step_ms, n_step, visible, slow=(100, 100), tail=30):
    def f(w, c):
        fast(c)
        for i in range(tail):
            if i < n_step:
                w.step_edge(step_ms, visible=visible)
            c(up_ms=slow[0], down_ms=slow[1])
    return f


# P1 chrony slew(조정이 wall-raw에 보임): 500 ppm(0.25 ms/0.5 s)·5000 ppm·8 ms/0.5 s. 점프 검사(10 ms) 아래
run('P1a slew 500ppm 30s', slow_after(0.25, 60, True, tail=60))
run('P1b slew 2ms/0.5s x15', slow_after(2, 15, True))
run('P1c step 9ms x3', slow_after(9, 3, True))
# P2 25 ms 단발(보이는 step): 점프 검사가 모두 막는가
run('P2 보이는 +25ms', slow_after(25, 1, True))
# P3 raw에도 반영되는(조정으로 안 보이는) 변화
run('P3 raw밖 8ms x4', slow_after(8, 4, False))
run('P3b raw밖 9ms x3, 편도 300', slow_after(9, 3, False, slow=(300, 300)))
# P4 raw 속도 편차가 drift 예산(100 ppm)을 넘음: 400 ppm
run('P4 raw 400ppm 60s', slow_after(0.2, 120, False, tail=120))
# P5 Edge 조정이 최신 표본 뒤에 생김(응답이 끊김): 모든 방식 공통
def p5(w, c):
    fast(c); w.step_edge(9, True); w.t += S // 2; w.health(); w.step_edge(9, True); w.t += S // 2; w.health(); w.step_edge(9, True); w.t += S // 2; w.health()
    d = w.m.evaluate(w.t)
    print('      P5 응답 1.5 s 없음 + 조정 27 ms: ok=%s reason=%s (참 θ %d ms)' % (d.ok, d.reason, w.theta // MS))
run('P5 프로브 공백', p5)
# P6 비대칭: 참 오차 21/25 ms 고정, 빠른·느린·한쪽만 빠른 프로브 무작위(조정 없음) → 교집합은 참값을 담으므로 통과하면 안 된다
for th in (21, -21, 25):
    def p6(w, c, th=th):
        rng = random.Random(th)
        w.theta = th * MS
        for _ in range(1200):
            c(up_ms=rng.choice((0.1, 2, 30, 150)), down_ms=rng.choice((0.1, 2, 30, 150)))
    run('P6 고정 θ=%+d 비대칭 600 s' % th, p6)
# P7 Central 쪽이 교환 중에 조정됨(IMPL은 Edge t2-t3 사이만 검사)
def p7(w, c):
    fast(c)
    orig = w.m.on_probe_reply
    def hooked(rep, t4, wall4):
        w.c_adj += 8 * MS                                      # t1 뒤, 응답 처리 전 Central +8 ms(E−C = theta−c_adj)
        return orig(rep, t4, wall4 + 8 * MS)
    for _ in range(3):
        w.m.on_probe_reply = hooked
        c(up_ms=100, down_ms=100)
    w.m.on_probe_reply = orig
    for _ in range(20):
        c(up_ms=100, down_ms=100)
run('P7 Central 교환 중 조정 -8ms x3', p7)
# P8 래치 뒤: reset_generation(새 세션)이면 근거·래치가 비는지
w = mk('IMPL')
for _ in range(10):
    w.cycle(up_ms=2, down_ms=2)
w.theta += 40 * MS; w.cycle(up_ms=2, down_ms=2)
a = w.m.latched_fault; w.m.reset_generation('cs')
print('[P8] IMPL 래치 %s → reset_generation: 래치 %s, 표본 %d개, established %s' % (a, w.m.latched_fault, len(w.m.samples), w.m.established))
