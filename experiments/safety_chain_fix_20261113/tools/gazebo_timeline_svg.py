"""gazebo_timeline_svg.py (from gazebo_r7_timeline_svg.py; r8: injection without end) - timeline of a run_office_r7 run (no matplotlib: the system one is broken against numpy 2): Gazebo ground-truth speed,
Gate /cmd_vel output v, Nav2 command (/cmd_vel_pre_cm) v, injection window and Gate state changes. usage: python3 tools/gazebo_r7_timeline_svg.py <run dir> <out.svg>"""
import json, sys
d, out = sys.argv[1], sys.argv[2]
gt = [l.split(',') for l in open(f'{d}/gt.csv').read().splitlines()[1:]]; gt = [(float(r[0]), float(r[5])) for r in gt]
ev = [json.loads(l) for l in open(f'{d}/events.jsonl')]
inj = next(e['t'] for e in ev if e['k'] == 'inject'); end = next((e['t'] for e in ev if e['k'] == 'inject_end'), inj + 0.05)   # r8 runs: SIGKILL has no end
WHAT = next(e.get('what', '') for e in ev if e['k'] == 'inject')[:60]
t0, t1 = inj - 6, inj + 14; W, H, L, T, PW, PH = 900, 360, 60, 30, 800, 260
X = lambda t: L + (t - t0) / (t1 - t0) * PW; Y = lambda v: T + PH - (v + 0.05) / 0.45 * PH
def line(pts, col, w=1.5): return f'<polyline fill="none" stroke="{col}" stroke-width="{w}" points="' + ' '.join(f'{X(t):.1f},{Y(v):.1f}' for t, v in pts if t0 <= t <= t1) + '"/>'
s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" font-family="sans-serif" font-size="11"><rect width="100%" height="100%" fill="white"/>',
     f'<rect x="{X(inj):.1f}" y="{T}" width="{X(end) - X(inj):.1f}" height="{PH}" fill="#fde2e2"/>', f'<text x="{X(inj) + 3:.1f}" y="{T + 12}">{WHAT}</text>']
for v in (0, 0.1, 0.2, 0.3, 0.4): s.append(f'<line x1="{L}" x2="{L + PW}" y1="{Y(v):.1f}" y2="{Y(v):.1f}" stroke="#ddd"/><text x="{L - 30}" y="{Y(v) + 4:.1f}">{v:.1f}</text>')
for n in range(-6, 15, 2): s.append(f'<line x1="{X(inj + n):.1f}" x2="{X(inj + n):.1f}" y1="{T + PH}" y2="{T + PH + 4}" stroke="#000"/><text x="{X(inj + n) - 6:.1f}" y="{T + PH + 15}">{n:+d}</text>')
s.append(line([(e['t'], e['v']) for e in ev if e['k'] == 'nav_cmd'], '#999'))
s.append(line([(e['t'], e['v']) for e in ev if e['k'] == 'gate_out'], '#d62728', 2))
s.append(line(gt, '#1f77b4', 2))
for e in ev:
    if e['k'] == 'gate_state' and t0 <= e['t'] <= t1: s.append(f'<line x1="{X(e["t"]):.1f}" x2="{X(e["t"]):.1f}" y1="{T}" y2="{T + PH}" stroke="#555" stroke-dasharray="3,3"/><text x="{X(e["t"]) + 2:.1f}" y="{T + PH - 4}" transform="rotate(-90 {X(e["t"]) + 2:.1f} {T + PH - 4})">{e["state"]}</text>')
s.append(f'<text x="{L}" y="18">Gazebo office LIMO, Gate candidate (SIM_ONLY): blue = ground-truth speed m/s, red = Gate /cmd_vel v, grey = Nav2 /cmd_vel_pre_cm v; x = s from injection</text></svg>')
open(out, 'w').write('\n'.join(s)); print(out)
