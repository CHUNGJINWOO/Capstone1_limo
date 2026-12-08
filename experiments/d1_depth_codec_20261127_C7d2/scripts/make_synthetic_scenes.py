#!/usr/bin/env python3
"""압축률이 낮아지는 조건을 *실프레임에서 파생*해 만든 합성 장면 npz 생성기(원본 npz·bag 불변, 출력은 별도 이름 `synthetic_*.npz`, 합성임을 파일명·json 에 표시).
입력: flat_floor_static_01.npz 에서 60프레임(균등 간격). 파생 장면(모두 16UC1, 무효=0):
  dense_s0     무효 픽셀을 *가장 가까운 유효값*으로 채움(무효 0 %), 잡음 없음   — 무효가 거의 없는 장면의 하한 가정(조각 상수 영역이 많아 비교적 잘 압축될 수 있음)
  dense_s2     dense + 가우시안 σ=2 mm  — 일반적인 센서 잡음
  dense_s5     dense + σ=5 mm            — 잡음이 큰 장면
  sparse_inv10 무효의 약 90 %만 채워 무효 ≈ 4~6 % 남김 + σ=2 mm  — 무효가 적은 현실적 장면
  texture      dense_s2 + 고주파 패턴(±15 mm 체커 4 px) — 복잡한 표면
  noise_worst  유효 범위(300~5000)에서 균등 난수  — 압축 불가 최악 경계(참고)
사용: python3 -s make_synthetic_scenes.py <frames 폴더>"""
import json, sys
import numpy as np
from scipy import ndimage
F = sys.argv[1]; d = np.load(F + '/flat_floor_static_01.npz')['depth']; idx = np.linspace(0, len(d) - 1, 60).astype(int); rng = np.random.default_rng(20261127)
def fill(f, keep_frac=0.0):
    inv = f == 0; _, (iy, ix) = ndimage.distance_transform_edt(inv, return_indices=True); g = f[iy, ix].copy()
    if keep_frac > 0: g[inv & (rng.random(f.shape) < keep_frac)] = 0
    return g
def add(g, sigma): n = np.round(rng.normal(0, sigma, g.shape)).astype(np.int32); h = g.astype(np.int32) + n * (g > 0); return np.clip(h, 0, 65535).astype(np.uint16)
out = {}
base = [fill(d[i]) for i in idx]
out['dense_s0'] = base
out['dense_s2'] = [add(b, 2) for b in base]
out['dense_s5'] = [add(b, 5) for b in base]
out['sparse_inv10'] = [add(fill(d[i], keep_frac=0.10), 2) for i in idx]
chk = ((np.indices((400, 640)).sum(0) // 4) % 2 * 30 - 15).astype(np.int32)
out['texture'] = [np.clip(a.astype(np.int32) + chk * (a > 0), 0, 65535).astype(np.uint16) for a in out['dense_s2']]
out['noise_worst'] = [rng.integers(300, 5001, (400, 640), dtype=np.uint16) for _ in idx]
for k, v in out.items():
    arr = np.stack(v); np.savez(f'{F}/synthetic_{k}.npz', depth=arr)
    json.dump(dict(synthetic=True, derived_from='flat_floor_static_01', scene=k, frames=len(arr), zero_ratio=float((arr == 0).mean())), open(f'{F}/synthetic_{k}.json', 'w'))
    print(k, arr.shape, 'zero ratio', round(float((arr == 0).mean()), 3))
