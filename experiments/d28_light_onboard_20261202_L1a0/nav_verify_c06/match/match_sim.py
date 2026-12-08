#!/usr/bin/env python3
"""[Claude-06] NAV T4/T5 오프라인: localization_worker.match_ratio 식(9c1b93f45432)을 그대로 옮겨(격자 3x3 팽창, 끝점 적중 비율),
저장 지도에서 합성 스캔(244빔, ±110°, mock_world 가정, 잡음 σ=0.02 m)을 쏘아 (a)맞는 초기위치 (b)어긋난 초기위치 (c)다른 지도에서 비교.
ROS·실차 없음. 사용: match_sim.py <출력json> [seed]"""
import json, math, re, sys
from pathlib import Path
import numpy as np
R = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/raw_results/limo_runs/20261202_field_d28_afternoon_clean_1')
MAPS = {'H': R/'saves_h107/2f2748be41994c7990bfc97523537d01/save-c40718ff2fea4d3a91c4b661cc1b1510',
        'MC': R/'saves2/save-527648a3c6ae4afea93471e94c012fb4'}
MATCH_OK, MATCH_LOST = .60, .40
NB, FOV, RMIN, RMAX, SIG = 244, math.radians(110), 0.05, 8.0, 0.02   # RMAX는 가정

def load(d):
    t = (d/'map.yaml').read_text(); y = {k.strip(): v.strip() for k, v in (l.split(':', 1) for l in t.splitlines() if ':' in l)}
    data = (d/'map.pgm').read_bytes(); m = re.match(rb'P5\s+(?:#[^\n]*\s+)*(\d+)\s+(\d+)\s+(\d+)\s', data); w, h, _ = map(int, m.groups())
    px = np.frombuffer(data[m.end():m.end()+w*h], dtype=np.uint8).reshape(h, w)
    occ = ((255-px.astype(np.float32))/255.0) > float(y['occupied_thresh'])      # worker와 같은 식(negate 0)
    dil = occ.copy()
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            dil |= np.roll(np.roll(occ, dr, 0), dc, 1)
    return dict(occ=occ, dil=dil, res=float(y['resolution']), origin=[float(x) for x in y['origin'].strip('[]').split(',')], w=w, h=h, free=px >= 250)

def cell(mp, x, y):
    col = np.floor((x-mp['origin'][0])/mp['res']).astype(int); row = mp['h']-1-np.floor((y-mp['origin'][1])/mp['res']).astype(int)
    return row, col

def raycast(mp, px, py, yaw, rng):
    a = yaw + np.linspace(-FOV, FOV, NB); step = mp['res']*0.5; ds = np.arange(RMIN, RMAX, step)
    xs = px+np.outer(np.cos(a), ds); ys = py+np.outer(np.sin(a), ds)
    row, col = cell(mp, xs, ys); inside = (row >= 0) & (row < mp['h']) & (col >= 0) & (col < mp['w'])
    hit = np.zeros(xs.shape, bool); hit[inside] = mp['occ'][row[inside], col[inside]]
    first = np.where(hit.any(1), hit.argmax(1), -1)
    r = np.where(first >= 0, ds[np.maximum(first, 0)], np.inf)
    r = np.where(np.isfinite(r), r+rng.normal(0, SIG, r.shape), r)
    return np.linspace(-FOV, FOV, NB), r

def ratio(mp, px, py, yaw, ang, r):
    """worker.match_ratio 와 같은 수식(변환은 이미 합성된 map→laser 자세 px,py,yaw 를 직접 받음)"""
    ok = np.isfinite(r) & (r > RMIN) & (r < RMAX*.98)
    if ok.sum() < 30: return None
    x = px+r[ok]*np.cos(ang[ok]+yaw); y = py+r[ok]*np.sin(ang[ok]+yaw)
    row, col = cell(mp, x, y); inside = (row >= 0) & (row < mp['h']) & (col >= 0) & (col < mp['w'])
    hits = np.zeros(col.size, bool); hits[inside] = mp['dil'][row[inside], col[inside]]
    return float(hits.mean())

def sample_poses(mp, rng, n):
    # 자유 칸이 주변 0.4 m 안에서 모두 자유인 곳만(실제로 로봇이 설 수 있는 곳), 스캔 유효 빔 ≥ 100
    fr = mp['free'].copy()
    k = 8
    for dr in range(-k, k+1):
        for dc in range(-k, k+1):
            fr &= np.roll(np.roll(mp['free'], dr, 0), dc, 1)
    rows, cols = np.nonzero(fr); out = []; tries = 0
    while len(out) < n and tries < 20000:
        tries += 1; i = rng.integers(len(rows)); row, col = rows[i], cols[i]
        x = mp['origin'][0]+(col+.5)*mp['res']; y = mp['origin'][1]+(mp['h']-1-row+.5)*mp['res']; yaw = rng.uniform(-math.pi, math.pi)
        ang, r = raycast(mp, x, y, yaw, rng)
        if np.isfinite(r).sum() >= 100: out.append((x, y, yaw, ang, r))
    return out

def stats(v):
    v = [x for x in v if x is not None]
    if not v: return None
    a = np.array(v); return dict(n=len(a), min=round(a.min(), 3), p5=round(np.percentile(a, 5), 3), median=round(float(np.median(a)), 3), p95=round(np.percentile(a, 95), 3), max=round(a.max(), 3),
                                 frac_ge_OK=round(float((a >= MATCH_OK).mean()), 3), frac_ge_LOST=round(float((a >= MATCH_LOST).mean()), 3), frac_ge_0p8=round(float((a >= .8).mean()), 3), frac_ge_0p9=round(float((a >= .9).mean()), 3), frac_ge_0p95=round(float((a >= .95).mean()), 3))

def main():
    out = Path(sys.argv[1]); seed = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    if out.exists(): sys.exit(f'이미 있음: {out}')
    rng = np.random.default_rng(seed); maps = {k: load(v) for k, v in MAPS.items()}; res = {'seed': seed, 'assumptions': dict(beams=NB, fov_deg=220, rmax=RMAX, noise_sigma=SIG), 'cases': {}}
    for name, mp in maps.items():
        other = maps['MC' if name == 'H' else 'H']; poses = sample_poses(mp, rng, 300)
        res['cases'][f'{name}:a_correct'] = stats([ratio(mp, x, y, yaw, ang, r) for x, y, yaw, ang, r in poses])
        for d in (0.3, 0.5, 1.0, 1.5, 2.0):
            res['cases'][f'{name}:b_offset_{d}m'] = stats([ratio(mp, x+d*math.cos(t), y+d*math.sin(t), yaw, ang, r) for (x, y, yaw, ang, r), t in zip(poses, rng.uniform(-math.pi, math.pi, len(poses)))])
        for d in (1.0, 1.5):   # 진행(헤딩) 방향 vs 직각 방향 오프셋: 복도 퇴화 확인
            res['cases'][f'{name}:b_offset_{d}m_along_heading'] = stats([ratio(mp, x+d*math.cos(yaw), y+d*math.sin(yaw), yaw, ang, r) for x, y, yaw, ang, r in poses])
            res['cases'][f'{name}:b_offset_{d}m_perpendicular'] = stats([ratio(mp, x-d*math.sin(yaw), y+d*math.cos(yaw), yaw, ang, r) for x, y, yaw, ang, r in poses])
        for dy in (10, 20, 30):
            res['cases'][f'{name}:b_yaw_{dy}deg'] = stats([ratio(mp, x, y, yaw+math.radians(dy), ang, r) for x, y, yaw, ang, r in poses])
        res['cases'][f'{name}:b_offset_1.5m_yaw_20deg'] = stats([ratio(mp, x+1.5*math.cos(t), y+1.5*math.sin(t), yaw+math.radians(20), ang, r) for (x, y, yaw, ang, r), t in zip(poses, rng.uniform(-math.pi, math.pi, len(poses)))])
        # (c) 다른 지도: 같은 지도 좌표계 자세로 평가(지도 이름만 다름). 다른 지도 안에서 같은 좌표가 비어 있어도 그대로 계산
        res['cases'][f'{name}:c_scan_on_{"MC" if name=="H" else "H"}_map_same_pose'] = stats([ratio(other, x, y, yaw, ang, r) for x, y, yaw, ang, r in poses])
        # (c') 다른 지도의 자유 칸 중 임의 자세(운영자가 다른 지도에서 임의 위치를 찍는 경우)
        op = sample_poses(other, rng, 300)
        res['cases'][f'{name}:c_scan_on_{"MC" if name=="H" else "H"}_map_random_pose'] = stats([ratio(other, x2, y2, y2yaw, ang, r) for (x, y, yaw, ang, r), (x2, y2, y2yaw, _, _) in zip(poses, op)])
    out.parent.mkdir(parents=True, exist_ok=True); out.write_text(json.dumps(res, indent=1, ensure_ascii=False))
    for k, v in res['cases'].items(): print(f'{k:50s}', {a:(float(b) if b is not None and not isinstance(b,int) else b) for a,b in (v or {}).items()})

main()
