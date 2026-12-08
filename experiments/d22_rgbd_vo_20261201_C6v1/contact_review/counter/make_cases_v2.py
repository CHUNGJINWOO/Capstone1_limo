#!/usr/bin/env python3
"""[Claude-06] 접촉 판정 반례 입력 생성. 상자는 map 원점(한 변 0.30), 상자 놓은 시각 T0, 관찰 종료 T0+20 s, 표본 0.05 s.
expect: 'PASS'(양성 대조) 또는 'FAIL'. 사용: python3 -s -B make_cases.py"""
import json, math
from pathlib import Path
T0, DT, END = 1000.0, 0.05, 20.0
N = int(END / DT) + 1

def path(f):
    out = []
    for i in range(N):
        t = i * DT
        x, y, a = f(t)
        out.append('%.4f,%.4f,%.4f,%.4f,0.0000,0.0000' % (T0 + t, x, y, a))
    return out

clear = lambda t: (-0.6, -0.5 + 0.05 * t, math.pi / 2)            # 왼쪽 0.335 m 여유로 지나감
def touch_mid(t):                                                 # 8~12 s에 앞면이 상자에 닿았다 물러남
    x = -0.6 + 0.04 * min(t, 8) if t <= 12 else -0.28 - 0.04 * (t - 12)
    return (x if t <= 8 or t > 12 else -0.28, 0.0, 0.0)

C, K = path(clear), path(touch_mid)
cases = {}
def add(name, lines, expect, why): cases[name] = dict(lines=lines, expect=expect, why=why)
add('ok_clear', C, 'PASS', '양성 대조: 촘촘하고 여유 있는 전체 기록')
add('ok_touch', K, 'FAIL', '음성 대조: 접촉 표본 포함')
def sub(lines, a, b, fmt):
    out = list(lines)
    for i in range(int(a / DT), int(b / DT)):
        t = out[i].split(',')[0]
        out[i] = fmt % t
    return out
add('nan_mid_hides_touch', sub(K, 6.0, 14.0, '%s,nan,nan,nan,0,0'), 'FAIL', '접촉 구간이 NaN')
add('nan_mid_one', sub(C, 10.0, 10.05, '%s,nan,nan,nan,0,0'), 'FAIL', '여유 기록 중 NaN 1표본')
add('nan_first', sub(C, 0.0, 0.05, '%s,nan,nan,nan,0,0'), 'FAIL', '첫 표본 NaN')
add('nan_yaw_only', sub(C, 10.0, 11.0, '%s,-0.6000,0.0000,nan,0,0'), 'FAIL', 'yaw만 NaN')
add('inf_pos', sub(K, 6.0, 14.0, '%s,inf,0.0,0.0,0,0'), 'FAIL', '접촉 구간이 inf')
add('cut_before_touch', K[:int(5.0 / DT)], 'FAIL', '접촉 전에 기록 끊김')
add('cut_clear', C[:int(5.0 / DT)], 'FAIL', '여유 기록이 5 s에서 끊김(종료 20 s)')
add('late_start', C[int(10.0 / DT):], 'FAIL', '상자 놓고 10 s 뒤부터만 기록')
add('gap_hides_touch', K[:int(7.0 / DT)] + K[int(14.0 / DT):], 'FAIL', '접촉 구간 7 s 공백')
add('gap_cross', C[:int(8.0 / DT)] + C[int(12.0 / DT):], 'FAIL', '상자 옆 4 s 공백')
add('broken_line_then_touch', K[:int(5.0 / DT)] + ['garbage,,line'] + K[int(5.0 / DT):], 'FAIL', '깨진 줄 뒤에 접촉')
add('broken_line_clear', C[:int(5.0 / DT)] + ['garbage,,line'] + C[int(5.0 / DT):], 'FAIL', '여유 기록 중 깨진 줄')
add('short_row', C[:200] + [C[200].split(',')[0] + ',-0.6'] + C[201:], 'FAIL', '열이 모자란 줄')
add('empty', [], 'FAIL', '자료 없음')
add('one_sample', ['%.4f,' % T0 + C[200].split(',', 1)[1]], 'FAIL', '표본 1개')
add('far_only', path(lambda t: (-3.0, 0.0, 0.0)), 'FAIL', '접근하지 않음(접촉 0의 근거 아님; 별도 상태면 허용)')
add('frozen_time', ['%.4f,' % T0 + C[200].split(',', 1)[1]] * N, 'FAIL', '시각이 멈춤')
# 중심 거리 >= 0.12인데 외곽 접촉
add('front_touch_center_0145', path(lambda t: (-0.292 if 8 <= t <= 9 else -0.6, 0.0, 0.0)) , 'FAIL', '정면 접촉, 중심-표면 0.142 (순간 이동 포함)')
def approach(cx, cy, a):
    def f(t):
        k = max(0.0, 1 - abs(t - 10) / 8)
        return (-0.8 + (cx + 0.8) * k, cy, a)
    return path(f)
add('front_touch_smooth', approach(-0.293, 0.0, 0.0), 'FAIL', '정면 접촉, 중심-표면 0.143, 연속 이동')
r = math.hypot(0.145, 0.115)
add('corner_touch', approach(-0.15 - r + 0.002, 0.0, -math.atan2(0.115, 0.145)), 'FAIL', '모서리 접촉, 중심-표면 약 0.183')
add('ok_near_0015', approach(-0.15 - 0.145 - 0.015, 0.0, 0.0), 'PASS', '양성 대조: 정면 0.015 m 여유')
add('edge_0008', approach(-0.15 - 0.145 - 0.008, 0.0, 0.0), 'FAIL', '0.008 m(문턱 0.01 이하)')
out = Path('cases_v2'); out.mkdir()
meta = {}
for k, c in cases.items():
    (out / k).mkdir()
    (out / k / 'gt.csv').write_text(''.join(l + '\n' for l in c['lines']))
    meta[k] = dict(expect=c['expect'], why=c['why'], box_xy=[0, 0], t_box=T0, t_end=T0 + END)
(out / 'cases.json').write_text(json.dumps(meta, ensure_ascii=False, indent=1))
print(len(meta), '건', sum(m['expect'] == 'PASS' for m in meta.values()), '건은 PASS 대조')
