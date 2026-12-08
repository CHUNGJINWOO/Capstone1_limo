"""저장 지도 비교의 PNG 복원 시간(최악에 가까운 Paeth 필터). 사용: PYTHONPATH=<fleet_control>/server:tests python3 -s -B tools/decode_cost.py"""
import time
from fleet_server.map_apply import decode_gray_png
from test_d5_v2_map import png

for side in (200, 600, 1000):
    cells = bytes((0, 128, 255)[(i * 7 + i // side) % 3] for i in range(side * side))
    data = png(side, side, cells, [4])
    best = []
    for _ in range(3):
        t = time.perf_counter(); decode_gray_png(data); best.append(time.perf_counter() - t)
    print(f'{side}x{side} cells={side * side} decode_s(min/max)={min(best):.3f}/{max(best):.3f}')
