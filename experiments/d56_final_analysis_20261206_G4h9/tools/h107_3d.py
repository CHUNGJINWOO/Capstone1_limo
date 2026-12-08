#!/usr/bin/env python3
"""[d56] H107 RTAB-Map(12-05 수동 주행 재생) 결과를 보고서용 그림으로 만든다. 입력은 모두 읽기 전용.

학습 메모
  * 점군 PLY 는 RTAB-Map 이 최적화한 자세로 쌓은 것이다. DB(rtabmap.db)는 sqlite 를 immutable 읽기 전용으로 연다.
  * Admin.opt_ids / opt_poses 는 zlib 압축된 최적화 자세(id, 3x4 행렬 12 float)다. Link.type: 0 이웃, 1 전역 루프 폐합, 2 근접(지역) 링크.
  * 그림은 PIL 과 numpy 만으로 정사영 투영 + z 버퍼로 그린다(matplotlib 이 이 환경 numpy 2 와 맞지 않음).
  * 측정되지 않은 곳은 비워 둔다(보간·생성 없음). 2D 격자와 3D 점군은 같은 RTAB-Map 좌표라서 겹치지만 대응점 오차는 검증하지 않았다.
사용: h107_3d.py <field1205_manual9_R1 폴더> <새 출력 폴더> [배율 K, 기본 1]
  배율 K: 픽셀 한 칸을 1/K 로 줄여 K 배 큰 그림을 만든다(점 크기도 K 배). r3 는 K=3 이고 점군·계산은 r2 와 같다.
"""
import sys, sqlite3, zlib, json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw

def read_ply(path):
    raw = open(path, 'rb').read(); end = raw.index(b'end_header\n') + 11
    head = raw[:end].decode().split('\n'); n = int(next(l.split()[2] for l in head if l.startswith('element vertex')))
    kinds = {'float': '<f4', 'uchar': 'u1'}; props = []
    for l in head[[i for i, x in enumerate(head) if x.startswith('element vertex')][0] + 1:]:
        if not l.startswith('property'): break
        _, k, nm = l.split(); props.append((nm, kinds[k]))
    return np.frombuffer(raw, np.dtype(props), n, end)

def height_color(z, lo, hi):
    """높이 → 색(파랑-청록-노랑-빨강). lo/hi 는 5/99.5 백분위."""
    t = np.clip((z - lo) / (hi - lo), 0, 1)
    r = np.clip(1.5 - np.abs(4 * t - 3), 0, 1); g = np.clip(1.5 - np.abs(4 * t - 2), 0, 1); b = np.clip(1.5 - np.abs(4 * t - 1), 0, 1)
    return (np.stack([r, g, b], 1) * 255).astype('u1')

def render(P, C, R, res, margin=0.5, splat=1, bg=255):
    """P: Nx3(회전된 좌표, x 오른쪽, y 위쪽, z 깊이=클수록 가까움). 가까운 점이 덮는다."""
    x, y = P[:, 0], P[:, 1]
    x0, y0 = x.min() - margin, y.min() - margin
    W = int((x.max() - x0 + margin) / res) + 1; H = int((y.max() - y0 + margin) / res) + 1
    order = np.argsort(P[:, 2], kind='stable'); px = ((x - x0) / res).astype(int)[order]; py = (H - 1 - ((y - y0) / res).astype(int))[order]; col = C[order]
    img = np.full((H, W, 3), bg, 'u1')
    for dx in range(splat):
        for dy in range(splat):
            xx = np.clip(px + dx, 0, W - 1); yy = np.clip(py + dy, 0, H - 1); img[yy, xx] = col
    return img, (x0, y0, res, H)

def rot(yaw, pitch):
    cy, sy, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]); Rx = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
    return Rx @ Rz

def main():
    src, out = Path(sys.argv[1]), Path(sys.argv[2]); out.mkdir(parents=True)
    K = int(sys.argv[3]) if len(sys.argv) > 3 else 1
    v = read_ply(src / 'export/cloud_cloud.ply'); P = np.stack([v['x'], v['y'], v['z']], 1).astype('f8'); C = np.stack([v['red'], v['green'], v['blue']], 1)
    lo, hi = np.percentile(P[:, 2], [5, 99.5]); H = height_color(P[:, 2], lo, hi)
    meta = {'points': int(len(P)), 'bbox_min': P.min(0).round(3).tolist(), 'bbox_max': P.max(0).round(3).tolist(), 'z_p5': float(lo), 'z_p995': float(hi)}
    # DB: 최적화 자세와 링크
    c = sqlite3.connect(f'file:{src}/rtabmap.db?mode=ro&immutable=1', uri=True)
    ids, poses = c.execute('select opt_ids,opt_poses from Admin').fetchone()
    ids = np.frombuffer(zlib.decompress(ids), '<i4'); M = np.frombuffer(zlib.decompress(poses), '<f4').reshape(-1, 12).astype('f8')
    pos = {int(i): M[k, [3, 7, 11]] for k, i in enumerate(ids)}
    links = c.execute('select from_id,to_id,type from Link').fetchall()
    loops = sorted({(min(a, b), max(a, b)) for a, b, t in links if t == 1 and a in pos and b in pos})
    prox = sorted({(min(a, b), max(a, b)) for a, b, t in links if t == 2 and a in pos and b in pos})
    meta.update({'opt_nodes': len(pos), 'loop_pairs_in_opt_graph': len(loops), 'proximity_pairs_in_opt_graph': len(prox), 'link_rows_by_type': {str(t): n for t, n in c.execute('select type,count(*) from Link group by type')}})
    traj = np.array([pos[i] for i in sorted(pos)])
    # 평면 투영(위에서): RGB / 높이색 / 높이색+궤적·그래프
    res = 0.02 / K
    for name, col in (('rgb', C), ('height', H)):
        img, t = render(P, col, None, res, splat=2 * K); Image.fromarray(img).save(out / f'top_{name}.png')
    def to_px(p):
        return ((p[0] - t[0]) / t[2], t[3] - 1 - (p[1] - t[1]) / t[2])
    img, t = render(P, H, None, res, splat=2 * K); im = Image.fromarray(img); d = ImageDraw.Draw(im)
    # 근접(지역) 링크 1,186쌍은 선이 화면을 덮어 그리지 않는다(개수는 meta.json)
    for a, b in loops: d.line([to_px(pos[a]), to_px(pos[b])], fill=(255, 0, 255), width=2 * K)
    d.line([to_px(p) for p in traj], fill=(0, 0, 0), width=2 * K)
    for p in traj[::6]: x, y = to_px(p); d.ellipse([x - 3 * K, y - 3 * K, x + 3 * K, y + 3 * K], fill=(0, 90, 255))
    s = to_px(traj[0]); e = to_px(traj[-1]); d.text((s[0] + 6, s[1] - 14), 'start', fill=(0, 0, 0)); d.text((e[0] + 6, e[1] + 4), 'end', fill=(0, 0, 0))
    im.save(out / 'top_height_posegraph.png')
    # 여러 방향(정사영): 비스듬히 4방향 + 옆면
    for nm, (yaw, pitch) in {'iso_a': (np.radians(30), np.radians(-55)), 'iso_b': (np.radians(120), np.radians(-55)), 'iso_c': (np.radians(210), np.radians(-55)), 'iso_d': (np.radians(300), np.radians(-55)), 'side_x': (0, np.radians(-90)), 'side_y': (np.radians(90), np.radians(-90))}.items():
        Q = (rot(yaw, pitch) @ (P - P.mean(0)).T).T
        # 카메라가 위쪽: 투영 y = 화면 위, 깊이 = z
        img, _ = render(np.stack([Q[:, 0], Q[:, 1], Q[:, 2]], 1), C, None, 0.025 / K, splat=2 * K); Image.fromarray(img).save(out / f'{nm}_rgb.png')
        if nm in ('iso_a', 'side_x'):
            img, _ = render(np.stack([Q[:, 0], Q[:, 1], Q[:, 2]], 1), H, None, 0.025 / K, splat=2 * K); Image.fromarray(img).save(out / f'{nm}_height.png')
    # 2D 격자(RTAB-Map 자체 격자)
    g = Image.open(src / 'traj/grid.pgm'); g.save(out / 'rtab_grid.png')
    np.savetxt(out / 'optimized_poses.csv', np.column_stack([ids, M[:, [3, 7, 11]]]), delimiter=',', header='node_id,x,y,z', comments='', fmt=['%d', '%.4f', '%.4f', '%.4f'])
    np.savetxt(out / 'loop_pairs.csv', np.array(loops), delimiter=',', header='node_a,node_b', comments='', fmt='%d')
    json.dump(meta, open(out / 'meta.json', 'w'), indent=1, ensure_ascii=False)
    print(json.dumps(meta, ensure_ascii=False))

main()
