import contextlib, io, sys, random
sys.argv = ['x', '0']
with contextlib.redirect_stdout(io.StringIO()):
    import prop
from harness import *
w = None
orig_eval = None
import harness
class W2(harness.World):
    def probe(self, a, b):
        self.last = (a, b, self.theta, self.t)
        r = super().probe(a, b); self.ret = r; return r
prop.World = W2
orig = harness.SyncMonitor.evaluate
n = [0]
def ev(self, now):
    d = orig(self, now)
    return d
real_trial = prop.trial
import harness as H
def hook(kind, seed):
    box = {}
    class W3(W2):
        def __init__(s, k):
            super().__init__(k); box['w'] = s
            e = s.m.evaluate
            def ee(now):
                d = e(now)
                if d.ok and abs(s.theta) > d.worst_abs_error_ns + 50_000 and n[0] < 4 and getattr(s, 'last', None) and s.ret is None:
                    n[0] += 1; p = s.m.last_probe
                    print('θ %.3f ms, 보고상한 %.3f, offset %.3f unc %.3f, rtt %.3f, 이번 프로브 up/down %.3f/%.3f, ret %s, p.seq %s, chrony %.3f, now-t4 %.3f' % (
                        s.theta / MS, d.worst_abs_error_ns / MS, d.offset_ns / MS, d.uncertainty_ns / MS, p.rtt_ns / MS, s.last[0] / MS, s.last[1] / MS, s.ret, p.seq, d.chrony_worst_ns / MS, (now - p.t4_c_mono_ns) / MS))
                return d
            s.m.evaluate = ee
    prop.World = W3
    print(real_trial(kind, seed))
hook('A', 3)
