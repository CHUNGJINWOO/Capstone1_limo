#!/usr/bin/env python3
"""RGB-D 3D 정합 기본 시험(오프라인). 사용(ROS setup 셸): reg3d.py <synth|sim|real> <새 실행 이름>
입력 점군은 local_data/d41_loc_1205/icp3d_<이름>/ (비공개), 결과 요약은 runs/<이름>.json.

학습 메모
  * synth : 정답을 아는 합성 장면(방+상자 / 앞 벽만 / 평행 복도). Scan-to-Map(여러 시점을 합친 지도에 한 프레임).
  * sim   : d37 Gazebo 기록(압축 RGB-D)과 Gazebo 참 자세(truth.tum). Scan-to-Scan(1 s 간격)과 Scan-to-Map.
  * real  : 11-30/12-01 실차 '정지' Depth 기록. 로봇이 안 움직였으므로 두 프레임의 참 이동은 0 이라고 가정한다(odom 흔들림 ≤1.6 cm).
            정지 반복성만 본다. 위치 추정 정확도가 아니다.
  * 3자유도(x, y, yaw)는 바닥 위 로봇에 맞는 제한이다. 6자유도는 높이·기울기까지 풀어서, 정보가 부족하면 그쪽으로 샌다.
  * own_* 는 여기서 만든 작은 구현, pcl_* 는 시스템 PCL 1.12.
"""
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.dont_write_bytecode = True
H = Path(__file__).resolve().parent
ROOT = H.parents[2]
PRIVBASE = ROOT / 'local_data/d41_loc_1205'
EXE = PRIVBASE / 'icp3d_build/pcl_reg'
OWN = ('own_p2plane6', 'own_p2plane3', 'own_gicp3', 'own_vgicp3')


def T2d(x, y, yaw, z=0.0, roll=0.0, pitch=0.0):
    cz, sz, cy, sy, cx, sx = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    T = np.eye(4)
    T[:3, :3] = np.array([[cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
                          [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
                          [-sy, cy * sx, cy * cx]])
    T[:3, 3] = (x, y, z)
    return T


def apply(T, p):
    return p @ T[:3, :3].T + T[:3, 3]


def voxel(c, size):
    key = np.floor(c[:, :3] / size).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    n = np.bincount(inv)
    return np.stack([np.bincount(inv, weights=c[:, k]) / n for k in range(6)], 1)


def cloud_from_depth(depth_m, rgb, K, T_base_cam, step=3):
    d = depth_m[::step, ::step]
    v, u = np.mgrid[0:depth_m.shape[0]:step, 0:depth_m.shape[1]:step]
    ok = (d > 0.3) & (d < 4.0)
    z = d[ok]
    p = np.stack([(u[ok] - K[2]) * z / K[0], (v[ok] - K[5]) * z / K[4], z], 1)
    col = rgb[::step, ::step][ok] if rgb is not None else np.full((len(z), 3), 128.0)
    return voxel(np.hstack([apply(T_base_cam, p), col]), 0.05)


# ---------------- 합성 장면 ----------------
OPT = np.array([[0, 0, 1, 0.084], [-1, 0, 0, 0.0], [0, -1, 0, 0.19], [0, 0, 0, 1.0]])    # 광학축 → base
KS = [454.8, 0, 319.5, 0, 454.8, 199.5]


def scene(name):
    B = [((-8, -8, -0.1), (12, 8, 0.0), (120, 120, 120))]                       # 바닥
    if name == 'room_boxes':
        B += [((3.0, -2, 0), (3.1, 2, 1.5), (200, 180, 160)), ((-1, 1.8, 0), (3, 1.9, 1.5), (160, 200, 160)),
              ((-1, -1.9, 0), (3, -1.8, 1.5), (160, 160, 200)), ((2.0, 0.4, 0), (2.4, 0.9, 0.45), (220, 60, 60)),
              ((1.6, -1.1, 0), (1.9, -0.7, 0.7), (60, 60, 220)), ((2.6, -0.2, 0), (3.0, 0.1, 0.25), (60, 200, 60))]
    elif name == 'flat_wall':
        B += [((2.4, -8, 0), (2.5, 8, 1.8), (200, 180, 160))]
    elif name == 'corridor':
        B += [((-8, 0.9, 0), (12, 1.0, 1.8), (160, 200, 160)), ((-8, -1.0, 0), (12, -0.9, 1.8), (160, 160, 200))]
    return B


def render(boxes, T_w_base, rng, dyn=False):
    T = T_w_base @ OPT
    v, u = np.mgrid[0:400:3, 0:640:3]
    ray = np.stack([(u - KS[2]) / KS[0], (v - KS[5]) / KS[4], np.ones_like(u, float)], -1).reshape(-1, 3)
    d = ray @ T[:3, :3].T
    o = T[:3, 3]
    best = np.full(len(d), np.inf)
    col = np.zeros((len(d), 3))
    extra = []
    if dyn:                                                                     # 지도에 없는 사람 크기 물체
        c = apply(T_w_base, np.array([[rng.uniform(0.9, 1.5), rng.uniform(-0.5, 0.5), 0.0]]))[0]
        extra = [((c[0] - .2, c[1] - .25, 0), (c[0] + .2, c[1] + .25, 1.6), (240, 220, 40))]
    for lo, hi, c in boxes + extra:
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (np.array(lo) - o) / d, (np.array(hi) - o) / d
        near, far = np.minimum(t1, t2).max(1), np.maximum(t1, t2).min(1)
        hit = (near <= far) & (near > 0) & (near < best)
        best[hit] = near[hit]
        col[hit] = c
    ok = np.isfinite(best) & (best > 0.3) & (best < 4.0)
    z = best[ok] + rng.normal(0, 1, ok.sum()) * (0.002 + 0.003 * best[ok] ** 2)
    pw = o + d[ok] * best[ok, None]
    check = (np.floor(pw / 0.25).sum(1) % 2)[:, None]                          # 세계 좌표 체크무늬(색 정보)
    col = col[ok] * (0.55 + 0.45 * check)
    pb = apply(OPT, ray[ok] * z[:, None])
    return voxel(np.hstack([pb, col]), 0.05)


def pairs_synth():
    for name in ('room_boxes', 'flat_wall', 'corridor'):
        boxes = scene(name)
        rng = np.random.default_rng(3)
        views = []
        for x in (-0.6, -0.2, 0.2, 0.6):
            for yaw in (-0.35, 0.35):
                T = T2d(x, rng.uniform(-0.2, 0.2), yaw)
                c = render(boxes, T, rng)
                c[:, :3] = apply(T, c[:, :3])
                views.append(c)
        tgt = voxel(np.vstack(views), 0.05)
        for cond, dm, dd, tilt, dyn in (('small', .10, 5, 0, False), ('large', .30, 15, 0, False), ('tilt', .10, 5, 1, False), ('dynamic', .10, 5, 0, True)):
            for k in range(12):
                r = np.random.default_rng(100 + k)
                gt = T2d(r.uniform(-0.3, 0.3), r.uniform(-0.2, 0.2), r.uniform(-0.25, 0.25))
                src = render(boxes, gt, r, dyn)
                th = r.uniform(-math.pi, math.pi)
                x, y = gt[0, 3] + dm * math.cos(th), gt[1, 3] + dm * math.sin(th)
                yaw = math.atan2(gt[1, 0], gt[0, 0]) + math.radians(dd) * r.choice([-1, 1])
                init = T2d(x, y, yaw, 0.03 * tilt, math.radians(2) * tilt, math.radians(-2) * tilt)
                yield f'{name}.{cond}.{k}', src, tgt, init, gt


# ---------------- Gazebo 기록 ----------------
def read_bag(path, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    ty = {t.name: t.type for t in r.get_all_topics_and_types()}
    while r.has_next():
        t, data, ts = r.read_next()
        if t in topics:
            yield t, deserialize_message(data, get_message(ty[t])), ts * 1e-9


def quat_T(q, p):
    x, y, z, w = q
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = p
    return T


def static_chain(path, child, base='base_footprint'):
    tf = {}
    for _, m, _ in read_bag(path, ['/tf_static']):
        for t in m.transforms:
            tr, q = t.transform.translation, t.transform.rotation
            tf[t.child_frame_id] = (t.header.frame_id, quat_T((q.x, q.y, q.z, q.w), (tr.x, tr.y, tr.z)))
    T, f = np.eye(4), child
    while f != base:
        if f not in tf:
            return None
        f, A = tf[f]
        T = A @ T
    return T


def pairs_sim():
    from PIL import Image
    import io
    d = ROOT / 'local_data/d37_rtab_runs/sim_office_rec2'
    bag = d / 'bag'
    T_bc = static_chain(bag, 'camera_color_optical_frame')
    if T_bc is None:
        T_bc = OPT
        print('주의: tf_static 에 카메라 변환이 없어 공칭값 사용')
    truth = np.loadtxt(d / 'truth.tum')
    tyaw = np.unwrap(2 * np.arctan2(truth[:, 6], truth[:, 7]))
    pose = lambda t: T2d(np.interp(t, truth[:, 0], truth[:, 1]), np.interp(t, truth[:, 0], truth[:, 2]), float(np.interp(t, truth[:, 0], tyaw)))
    dep, rgb, K = {}, {}, None
    for t, m, _ in read_bag(bag, ['/rec/depth/compressed', '/rec/rgb/compressed', '/rec/camera_info']):
        key = round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 3)
        if t.endswith('camera_info'):
            K = list(m.k)
        else:
            (dep if 'depth' in t else rgb)[key] = bytes(m.data)
    keys = sorted(set(dep) & set(rgb))

    def frame(k):
        z = np.array(Image.open(io.BytesIO(dep[k]))).astype(np.float64) * 1e-3
        c = np.array(Image.open(io.BytesIO(rgb[k])).convert('RGB')).astype(np.float64)
        return cloud_from_depth(z, c, K, T_bc)
    rng = np.random.default_rng(11)
    step = 5                                                                    # 5 Hz 기록 → 1 s
    moving = [i for i in range(step, len(keys)) if np.linalg.norm(pose(keys[i])[:2, 3] - pose(keys[i - step])[:2, 3]) > 0.03
              or abs(math.acos(max(-1, min(1, (np.trace(pose(keys[i - step])[:3, :3].T @ pose(keys[i])[:3, :3]) - 1) / 2)))) > math.radians(3)]
    for n, i in enumerate(moving[::max(1, len(moving) // 40)][:40]):
        gt = np.linalg.inv(pose(keys[i - step])) @ pose(keys[i])
        yield f'sim.scan2scan.{n}', frame(keys[i]), frame(keys[i - step]), np.eye(4), gt
    maps = []
    for i in range(0, len(keys), 8):
        c = frame(keys[i])
        c[:, :3] = apply(pose(keys[i]), c[:, :3])
        maps.append(c)
    full = voxel(np.vstack(maps), 0.05)
    for n, i in enumerate(range(4, len(keys), max(1, len(keys) // 40))):
        gt = pose(keys[i])
        near = full[np.linalg.norm(full[:, :2] - gt[:2, 3], axis=1) < 5.0]
        th = rng.uniform(-math.pi, math.pi)
        init = T2d(0.15 * math.cos(th), 0.15 * math.sin(th), 0) @ gt
        yaw = math.atan2(init[1, 0], init[0, 0]) + math.radians(8) * rng.choice([-1, 1])
        yield f'sim.scan2map.{n}', frame(keys[i]), near, T2d(init[0, 3], init[1, 3], yaw), gt


def pairs_real():
    rng = np.random.default_rng(23)
    for tag in ('20261130_field_190726', '20261130_field_195838', '20261130_field_210910'):
        bag = ROOT / 'local_data/raw_results/limo_runs' / tag / 'data/bag'
        frames, K = [], None
        for t, m, ts in read_bag(bag, ['/camera/depth/image_raw', '/camera/depth/camera_info']):
            if t.endswith('camera_info'):
                K = list(m.k)
            elif m.encoding == '16UC1':
                frames.append(np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width).astype(np.float64) * 1e-3)
        idx = np.linspace(len(frames) // 4, len(frames) - 1, 12).astype(int)
        base = cloud_from_depth(frames[0], None, K, OPT)
        for n, i in enumerate(idx):
            th = rng.uniform(-math.pi, math.pi)
            init = T2d(0.10 * math.cos(th), 0.10 * math.sin(th), math.radians(5) * rng.choice([-1, 1]))
            yield f'real_{tag[-6:]}.static.{n}', cloud_from_depth(frames[i], None, K, OPT), base, init, np.eye(4)


# ---------------- 자체 구현 ----------------
def normals_cov(p, tree):
    _, i = tree.query(p, k=15)
    nb = p[i] - p[i].mean(1, keepdims=True)
    w, v = np.linalg.eigh(np.einsum('nki,nkj->nij', nb, nb) / 15)
    n = v[:, :, 0]
    C = np.einsum('ni,nj->nij', v[:, :, 2], v[:, :, 2]) + np.einsum('ni,nj->nij', v[:, :, 1], v[:, :, 1]) + 0.01 * np.einsum('ni,nj->nij', n, n)
    return n, C


def exp6(x):
    w, t = x[:3], x[3:]
    th = np.linalg.norm(w)
    T = np.eye(4)
    if th > 1e-12:
        k = w / th
        Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        T[:3, :3] = np.eye(3) + math.sin(th) * Kx + (1 - math.cos(th)) * Kx @ Kx
    T[:3, 3] = t
    return T


def own(method, src, tgt, init):
    t0 = time.perf_counter()
    P, Q = src[:, :3], tgt[:, :3]
    T = init.copy()
    dof = [2, 3, 4] if method.endswith('3') else [0, 1, 2, 3, 4, 5]
    if method == 'own_vgicp3':
        key = np.floor(Q / 0.25).astype(np.int64)
        _, inv = np.unique(key, axis=0, return_inverse=True)
        means, covs = [], []
        for j in np.flatnonzero(np.bincount(inv) >= 5):
            q = Q[inv == j]
            m = q.mean(0)
            w, v = np.linalg.eigh((q - m).T @ (q - m) / len(q))
            means.append(m)
            covs.append(v @ np.diag(np.maximum(w, [max(1e-4, .01 * w[2])] * 3)) @ v.T)
        Q, Cq = np.array(means), np.array(covs)
        tree = cKDTree(Q)
    else:
        tree = cKDTree(Q)
        nq, Cq = normals_cov(Q, tree)
    if 'gicp' in method:
        _, Cp = normals_cov(P, cKDTree(P))
    ok, lam = False, 0.0
    for _ in range(40):
        p = apply(T, P)
        d, j = tree.query(p)
        m = d < (0.5 if method == 'own_vgicp3' else 0.35)
        if m.sum() < 50:
            break
        p, j = p[m], j[m]
        e = p - Q[j]
        if 'p2plane' in method:
            n = nq[j]
            r = np.einsum('ni,ni->n', n, e)
            J = np.hstack([np.cross(p, n), n])[:, dof]
            w = np.minimum(1.0, 0.05 / np.maximum(np.abs(r), 1e-9))
            Hm = (J * w[:, None]).T @ J
            g = -(J * w[:, None]).T @ r
            lam = float(np.linalg.eigvalsh(n[:, :2].T @ n[:, :2] / len(n))[0])    # 수평 병진 관측 가능성
        else:
            R = T[:3, :3]
            W = np.linalg.inv(Cq[j] * 1e-2 + R @ Cp[m] @ R.T * 1e-2 + np.eye(3) * 1e-6)
            S = np.zeros((len(p), 3, 3))
            S[:, 0, 1], S[:, 0, 2], S[:, 1, 0] = p[:, 2], -p[:, 1], -p[:, 2]
            S[:, 1, 2], S[:, 2, 0], S[:, 2, 1] = p[:, 0], p[:, 1], -p[:, 0]       # -[p]x
            J = np.concatenate([S, np.broadcast_to(np.eye(3), S.shape)], 2)[:, :, dof]
            e2 = np.einsum('ni,nij,nj->n', e, W, e)
            k = np.minimum(1.0, 3.0 / np.maximum(np.sqrt(e2), 1e-9))
            JW = np.einsum('n,nij,nik->njk', k, J, W)
            Hm = np.einsum('nij,njk->ik', JW, J)
            g = -np.einsum('nij,nj->i', JW, e)
        x = np.zeros(6)
        x[dof] = np.linalg.solve(Hm + np.eye(len(dof)) * max(1e-6, 1e-5 * np.trace(Hm)), g)
        x /= max(1.0, np.linalg.norm(x[3:]) / 0.2, np.linalg.norm(x[:3]) / 0.25)
        T = exp6(x) @ T
        if np.linalg.norm(x) < 1e-5:
            ok = True
            break
    return ok, (time.perf_counter() - t0) * 1e3, T, lam


def error(T, gt):
    E = np.linalg.inv(gt) @ T
    rot = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(E[:3, :3]) - 1) / 2))))
    xy = math.hypot(T[0, 3] - gt[0, 3], T[1, 3] - gt[1, 3])
    return float(np.linalg.norm(E[:3, 3])), rot, xy, abs(float(T[2, 3] - gt[2, 3]))


def main():
    kind, name = sys.argv[1], sys.argv[2]
    priv = PRIVBASE / f'icp3d_{name}'
    out = H / 'runs' / f'{name}.json'
    if priv.exists() or out.exists():
        raise SystemExit('이미 있음: ' + name)
    priv.mkdir(parents=True)
    gen = dict(synth=pairs_synth, sim=pairs_sim, real=pairs_real)[kind]
    rows, lines, truths, sizes = [], [], {}, []
    for pname, src, tgt, init, gt in gen():
        fs, ft = priv / f'{pname}.src.bin', priv / f'{pname}.tgt.bin'
        src.astype(np.float32).tofile(fs)
        tgt.astype(np.float32).tofile(ft)
        lines.append(' '.join([pname, str(fs), str(ft)] + ['%.8f' % v for v in init.ravel()]))
        truths[pname] = (gt, init)
        sizes.append((len(src), len(tgt)))
        e = error(init, gt)
        rows.append(dict(pair=pname, method='init_only', ok=True, ms=0.0, err=e))
        for m in OWN:
            ok, ms, T, lam = own(m, src, tgt, init)
            rows.append(dict(pair=pname, method=m, ok=ok, ms=ms, err=error(T, gt), lam=lam))
    (priv / 'list.txt').write_text('\n'.join(lines) + '\n')
    p = subprocess.run([str(EXE), str(priv / 'list.txt')], capture_output=True, text=True, timeout=1500)
    (priv / 'pcl.out').write_text(p.stdout)
    (priv / 'pcl.err').write_text(p.stderr)
    for line in p.stdout.splitlines():
        a = line.split()
        if len(a) != 20:
            continue
        T = np.array(a[4:], float).reshape(4, 4)
        rows.append(dict(pair=a[0], method=a[1], ok=a[2] == '1', ms=float(a[3]), err=error(T, truths[a[0]][0])))
    summary = []
    groups = sorted({'.'.join(r['pair'].split('.')[:2]) for r in rows})
    for g in groups:
        for m in sorted({r['method'] for r in rows}):
            v = [r for r in rows if r['method'] == m and r['pair'].startswith(g + '.')]
            if not v:
                continue
            E = np.array([r['err'] for r in v])
            s = dict(group=g, method=m, n=len(v), success=round(float(((E[:, 0] < .05) & (E[:, 1] < 2)).mean()), 3),
                     trans_m_p50_p95=[round(float(q), 3) for q in np.percentile(E[:, 0], (50, 95))],
                     rot_deg_p50=round(float(np.median(E[:, 1])), 2), xy_m_p50=round(float(np.median(E[:, 2])), 3),
                     z_m_p50=round(float(np.median(E[:, 3])), 3), ms_p50=round(float(np.median([r['ms'] for r in v])), 1))
            if 'lam' in v[0]:
                s['lam_xy_p50'] = round(float(np.median([r.get('lam', 0) for r in v])), 3)
            summary.append(s)
    res = dict(kind=kind, pairs=len(lines), pcl_rc=p.returncode, points_src_tgt_median=[int(q) for q in np.median(sizes, 0)], summary=summary)
    with open(out, 'x') as f:
        json.dump(res, f, indent=0)
    print('pairs', len(lines), 'pcl_rc', p.returncode, 'points', res['points_src_tgt_median'])
    for s in summary:
        print(s['group'], s['method'], 'n', s['n'], 'ok', s['success'], 't', s['trans_m_p50_p95'], 'rot', s['rot_deg_p50'], 'z', s['z_m_p50'], 'ms', s['ms_p50'], s.get('lam_xy_p50', ''))


if __name__ == '__main__':
    main()
