#!/usr/bin/env python3
"""[Claude-06] P7b: 빠른 프로브의 t1~t4 사이에 Central 벽시계가 δ만큼 조정될 때 IMPL의 보고 상한 vs 참값."""
import runpy, contextlib, io
with contextlib.redirect_stdout(io.StringIO()):
    g = runpy.run_path('counter_iv_fix_snap3.py')
mk, MS = g['mk'], g['MS']
for base in (0, 15, -15):
    for d_ms in (8, -8, 4, -4):
        w = mk('IMPL'); w.theta = base * MS
        for _ in range(30):
            w.cycle(up_ms=2, down_ms=2)
        orig = w.m.on_probe_reply
        def hooked(rep, t4, wall4, d=int(d_ms * MS)):
            w.c_adj += d
            return orig(rep, t4, wall4 + d)
        w.m.on_probe_reply = hooked
        x = w.cycle(up_ms=2, down_ms=2)
        w.m.on_probe_reply = orig
        after = [w.cycle(up_ms=60, down_ms=60) for _ in range(40)]
        lo, hi, _ = w.m.last_bounds
        under = sum(a.ok and abs(w.theta - w.c_adj) > a.worst_abs_error_ns for a in after); over = sum(a.ok and abs(w.theta - w.c_adj) > 20 * MS for a in after)
        print('θ0 %+d, Central %+d ms 교환 중 조정 → 직후 %s, 이후 40개 중 ok %d, 참 |θ| %.1f ms, 참값>보고상한 %d개, 래치 %s, 참>20 통과 %d개' % (
            base, d_ms, x.reason, sum(a.ok for a in after), abs(w.theta - w.c_adj) / MS, under, w.m.latched_fault, over))
