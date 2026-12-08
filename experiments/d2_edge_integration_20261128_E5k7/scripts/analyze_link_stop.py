"""링크 단절 후 '마지막 비영 출력 시각'으로 정지 지연을 다시 계산한다. (driver 의 'first zero after down' 지표는 출력 스트림에 구동 중에도 영 행이 섞여 있어 *너무 낮게* 나온다 — 신뢰하지 않는다.)
정의: 단절 명령 시각 t_down 이후 3 s 안에서 마지막 비영(|vx|>1e-6) 출력 행의 시각 − t_down. 같은 호스트 시계. 사용: analyze_link_stop.py <실행 폴더>"""
import sys
from pathlib import Path
d = Path(sys.argv[1]); ev = [l.split() for l in (d / 'link_events.txt').read_text().splitlines() if l.split() and l.split()[0] in ('down', 'up', 'gate_restart', 'reset')]
rows = []
for l in open(d / 'edge_out.csv'):
    p = l.strip().split(',')
    if len(p) == 3:
        try: rows.append((float(p[0]), float(p[1])))
        except ValueError: pass
for e in ev:
    if e[0] != 'down': continue
    t = float(e[1]); nz = [r[0] for r in rows if t <= r[0] <= t + 3.0 and abs(r[1]) > 1e-6]
    print(f'{d.name} down@{t:.2f}: nonzero rows after down = {len(nz)}; last nonzero at +{(max(nz) - t) * 1000:.0f} ms' if nz else f'{d.name} down@{t:.2f}: no nonzero after down')
