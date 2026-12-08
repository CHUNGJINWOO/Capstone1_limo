#!/usr/bin/env python3
"""견고성 결과 집계. 사용: aggregate_robust.py <결과 폴더>"""
import json, sys, glob, collections, re
R = sys.argv[1]
print('| 코덱 | 시도 | 정상 거부(CodecError) | 원본과 동일 복원 | **잘못된 픽셀을 성공으로 반환** | 기타 예외 | 충돌(프로세스 사망) | 경계 입력 인코드 압축률(최소~최대) | 시도당 최대 ms |')
print('|---|---|---|---|---|---|---|---|---|')
for c in ['raw', 'rvl', 'png1', 'png3', 'lz4', 'zstd1', 'zstd3']:
    res = []
    for f in sorted(glob.glob(f'{R}/{c}.part*.json')):
        try: res += json.load(open(f))['results']
        except Exception: pass
    cr = len(open(f'{R}/{c}.crashes').read().splitlines())
    k = collections.Counter(r[2] for r in res)
    ratios = [float(re.search(r'ratio=([\d.]+)', r[4]).group(1)) for r in res if r[1].split('_')[0] in ('all', 'uniform', 'noise', 'checker', 'single', 'one', 'ramp', 'real') and 'ratio=' in r[4]]
    print(f"| {c} | {len(res)} | {k['rejected']} | {k['ok_exact']} | {k['WRONG_PIXELS']} | {k['other_exception']} | {cr} | {min(ratios):.3f}~{max(ratios):.1f} | {max(r[3] for r in res):.1f} |")
print()
print('상세(문제가 있는 시도만):')
for c in ['raw', 'rvl', 'png1', 'png3', 'lz4', 'zstd1', 'zstd3']:
    for f in sorted(glob.glob(f'{R}/{c}.part*.json')):
        for r in json.load(open(f))['results']:
            if r[2] in ('WRONG_PIXELS', 'other_exception'): print(' ', c, r)
print('경계 입력 압축률(코덱별):')
for c in ['rvl', 'png3', 'lz4', 'zstd3']:
    for r in json.load(open(f'{R}/{c}.part0.json'))['results']:
        if r[1] in ('all_zero', 'all_max_65535', 'uniform_noise_0_65535', 'noise_valid_range_300_5000', 'checker_0_5000'): print(f'  {c:6} {r[1]:28} {r[2]} {r[4]}')
