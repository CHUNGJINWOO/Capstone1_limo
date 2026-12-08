import contextlib, io, runpy, sys
with contextlib.redirect_stdout(io.StringIO()):
    g = runpy.run_path(sys.argv[1])
mk, MS = g['mk'], g['MS']
w = mk('IMPL'); w.theta = 0
for _ in range(30): w.cycle(up_ms=2, down_ms=2)
orig = w.m.on_probe_reply
def hooked(rep, t4, wall4, d=8 * MS):
    w.c_adj += d
    if len(sys.argv) > 2: w.theta -= d
    return orig(rep, t4, wall4 + d)
w.m.on_probe_reply = hooked; w.cycle(up_ms=2, down_ms=2); w.m.on_probe_reply = orig
for i in range(3):
    a = w.cycle(up_ms=60, down_ms=60)
    print('theta %.1f c_adj %.1f | offset=theta-c_adj %.1f | ok %s worst %s bounds %s | latest probe offset %.1f' % (w.theta / MS, w.c_adj / MS, (w.theta - w.c_adj) / MS, a.ok, None if a.worst_abs_error_ns is None else round(a.worst_abs_error_ns / MS, 2), [round(x / MS, 2) for x in w.m.last_bounds[:2]], w.m.last_probe.offset_ns / MS))
