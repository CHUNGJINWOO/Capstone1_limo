#!/usr/bin/env python3
"""[Claude-06] 과거 실차 바닥 기록을 같은 조건으로 다시 맞춰, camera_link 높이·pitch가 흩어지는 원인(맞춤 도구·물체·거리 왜곡·시간·구성)을
가른다. rosbag 읽기 전용(immutable), ROS 노드 없음. TF를 정하거나 적용하지 않는다.
좌표: floor 법선 n(위쪽, camera_link 좌표)에서 pitch(+아래) = atan2(-n_x, n_z), roll = atan2(n_y, n_z), 높이 = camera_link 원점에서 평면까지 거리.
사용: python3 -s -B floor_fit.py <새 결과.json>"""
import json, math, sqlite3, sys
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage

R = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/raw_results/limo_runs')
BAGS = {
    '1127_chair': R / '20261127T085244_session_v3b_static_record_chair_wardrobe_static_03',
    '1127_flat_a': R / '20261127T093303_session_v3b_static_record_flat_floor_static_01',
    '1127_flat_b': R / '20261127T100235_session_v3b_static_record_flat_floor_static_02',
    '1130_f5depth': R / '20261130_field_192001/data/181450_f5depth',
    '1201_1907': R / '20261130_field_190726', '1201_1958': R / '20261130_field_195838',
    '1201_2109': R / '20261130_field_210910', '1201_2114': R / '20261130_field_211405',
}


def quat_T(q, t):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w); x, y, z, w = x / n, y / n, z / n, w / n
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [t.x, t.y, t.z]
    return m


def load(folder, nframes=60):
    dbs = sorted(folder.rglob('*.db3'))
    db = max(dbs, key=lambda p: p.stat().st_size)
    c = sqlite3.connect('file:%s?mode=ro&immutable=1' % db, uri=True)
    t = {n: i for i, n in c.execute('select id,name from topics')}
    tf = {}
    for name in ('/tf_static', '/tf'):
        if name in t:
            for (d,) in c.execute('select data from messages where topic_id=? order by timestamp limit 300', (t[name],)):
                for x in deserialize_message(d, TFMessage).transforms:
                    if name == '/tf_static' or x.child_frame_id not in tf:
                        tf[x.child_frame_id] = (x.header.frame_id, quat_T(x.transform.rotation, x.transform.translation))
    info = deserialize_message(c.execute('select data from messages where topic_id=? limit 1', (t['/camera/depth/camera_info'],)).fetchone()[0], CameraInfo)
    ids = c.execute('select id,timestamp from messages where topic_id=? order by timestamp', (t['/camera/depth/image_raw'],)).fetchall()
    pick = [ids[int(i)] for i in np.linspace(0, len(ids) - 1, min(nframes, len(ids)))]
    frames = []; frame = None
    for i, ts in pick:
        m = deserialize_message(c.execute('select data from messages where id=?', (i,)).fetchone()[0], Image)
        frame = m.header.frame_id
        a = np.frombuffer(bytes(m.data), np.uint16 if m.encoding != '32FC1' else np.float32).reshape(m.height, m.width).astype(float)
        frames.append(a * (1e-3 if m.encoding != '32FC1' else 1.0))
    dur = (ids[-1][1] - ids[0][1]) * 1e-9
    c.close()
    return np.stack(frames), info, tf, frame, db, len(ids), dur


def to_link(tf, frame):
    m = np.eye(4); f = frame
    for _ in range(10):
        if f == 'camera_link':
            return m
        p, T = tf[f]; m, f = T @ m, p
    raise KeyError('camera_link 없음 %s' % frame)


def median_depth(stack):
    s = np.where((stack > 0.2) & (stack < 4.0), stack, np.nan)
    ok = np.isfinite(s).sum(0)
    srt = np.sort(np.where(np.isfinite(s), s, np.inf), axis=0)
    med = np.take_along_axis(srt, (np.maximum(ok, 1) // 2)[None], 0)[0]
    return np.where(ok >= max(1, len(stack) // 2), med, np.nan)


def points(med, info, T, stride=2):
    h, w = med.shape
    v, u = np.mgrid[0:h:stride, 0:w:stride]; z = med[::stride, ::stride]
    ok = np.isfinite(z)
    z, u, v = z[ok], u[ok], v[ok]
    p = np.stack(((u - info.k[2]) / info.k[0] * z, (v - info.k[5]) / info.k[4] * z, z), 1)
    return p @ T[:3, :3].T + T[:3, 3], z, u, v


def ransac(P, thr, rng, iters=400):
    s = P[rng.choice(len(P), min(len(P), 3000), replace=False)]
    idx = rng.integers(0, len(s), (iters, 3))
    a, b, c = s[idx[:, 0]], s[idx[:, 1]], s[idx[:, 2]]
    n = np.cross(b - a, c - a); L = np.linalg.norm(n, axis=1)
    good = L > 1e-6; n = n[good] / L[good, None]; a = a[good]
    n *= np.sign(n[:, 2:3] + 1e-12)
    keep = n[:, 2] > math.cos(math.radians(20)); n, a = n[keep], a[keep]
    d = -(n * a).sum(1)
    keep = (d > 0.10) & (d < 0.30); n, d = n[keep], d[keep]          # 카메라 아래 0.10~0.30 m의 평면만(바닥 후보)
    if not len(n):
        return None
    score = np.array([(np.abs(s @ ni + di) < thr).sum() for ni, di in zip(n, d)])
    k = int(score.argmax())
    return n[k], d[k]


def refit(P, n, d, thr):
    m = np.abs(P @ n + d) < thr
    if m.sum() < 200:
        return n, d, m
    q = P[m]; c = q.mean(0); u, s, vt = np.linalg.svd(q - c, full_matrices=False); n = vt[2]
    if n[2] < 0: n = -n
    return n, -float(n @ c), m


def largest_component(mask_img):
    seen = np.zeros_like(mask_img, bool); best = []
    H, W = mask_img.shape
    for sy, sx in zip(*np.nonzero(mask_img)):
        if seen[sy, sx]: continue
        stack = [(sy, sx)]; seen[sy, sx] = True; comp = []
        while stack:
            y, x = stack.pop(); comp.append((y, x))
            for ny, nx in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
                if 0 <= ny < H and 0 <= nx < W and mask_img[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True; stack.append((ny, nx))
        if len(comp) > len(best): best = comp
    out = np.zeros_like(mask_img, bool)
    if best:
        yy, xx = zip(*best); out[list(yy), list(xx)] = True
    return out


def angles(n, d):
    return dict(pitch=round(math.degrees(math.atan2(-n[0], n[2])), 3), roll=round(math.degrees(math.atan2(n[1], n[2])), 3), height=round(float(d), 4))


def fit(P, z, u, v, sel, method, rng, shape):
    Q = P[sel]
    if len(Q) < 800:
        return None
    thr = {'loose30': 0.030, 'mid8': 0.008, 'robust': 0.010}[method]
    r = ransac(Q, thr, rng)
    if r is None:
        return None
    n, d = r
    if method == 'loose30':
        n, d, m = refit(Q, n, d, thr)
    else:
        n, d, m = refit(Q, n, d, thr)
        if method == 'robust':
            for _ in range(5):
                res = Q @ n + d
                s = max(0.004, 3 * 1.4826 * np.median(np.abs(res[m] - np.median(res[m]))))
                n, d, m = refit(Q, n, d, min(s, 0.010))
            img = np.zeros(shape, bool); img[v[sel][m] // 2, u[sel][m] // 2] = True
            comp = largest_component(img)
            cm = np.zeros(len(Q), bool); cm[m] = comp[v[sel][m] // 2, u[sel][m] // 2]
            if cm.sum() > 800:
                q = Q[cm]; c = q.mean(0); n = np.linalg.svd(q - c, full_matrices=False)[2][2]
                if n[2] < 0: n = -n
                d = -float(n @ c); m = cm
    res = Q[m] @ n + d
    return dict(angles(n, d), n_pts=int(m.sum()), frac=round(float(m.mean()), 3), rms_mm=round(float(np.sqrt(np.mean(res ** 2)) * 1000), 2),
                x_range=[round(float(np.percentile(Q[m][:, 0], 2)), 2), round(float(np.percentile(Q[m][:, 0], 98)), 2)],
                y_range=[round(float(np.percentile(Q[m][:, 1], 2)), 2), round(float(np.percentile(Q[m][:, 1], 98)), 2)], normal=[float(a) for a in n], d=float(d))


def main():
    out = Path(sys.argv[1]); assert not out.exists()
    res = {}
    for name, folder in BAGS.items():
        stack, info, tf, frame, db, total, dur = load(folder)
        T = to_link(tf, frame)
        med = median_depth(stack)
        P, z, u, v = points(med, info, T)
        rng = np.random.default_rng(1)
        shape = (med.shape[0] // 2 + 1, med.shape[1] // 2 + 1)
        low = v >= med.shape[0] * 0.5
        forward = (P[:, 0] > 0.25) & (P[:, 0] < 1.8)
        central = np.abs(P[:, 1]) < 0.30
        r = dict(db=str(db.relative_to(R)), frames=total, used=len(stack), dur_s=round(dur, 1), optical_frame=frame, fx=round(info.k[0], 2), cy=round(info.k[5], 2),
                 valid_lower=round(float(np.isfinite(med[med.shape[0] // 2:]).mean()), 3), opt_in_link=angles(T[:3, :3] @ np.array([0, -1.0, 0]), 0) if False else None)
        base = low & forward
        r['loose30_all'] = fit(P, z, u, v, base, 'loose30', rng, shape)
        r['mid8_all'] = fit(P, z, u, v, base, 'mid8', rng, shape)
        r['mid8_central'] = fit(P, z, u, v, base & central, 'mid8', rng, shape)
        r['robust_central'] = fit(P, z, u, v, base & central, 'robust', rng, shape)
        for wname, lo, hi in (('near', 0.30, 0.70), ('mid', 0.50, 1.00), ('far', 0.80, 1.60)):
            r['robust_' + wname] = fit(P, z, u, v, base & central & (P[:, 0] >= lo) & (P[:, 0] < hi), 'robust', rng, shape)
        r['robust_left'] = fit(P, z, u, v, base & (P[:, 1] > 0.05) & (P[:, 1] < 0.5), 'robust', rng, shape)
        r['robust_right'] = fit(P, z, u, v, base & (P[:, 1] < -0.05) & (P[:, 1] > -0.5), 'robust', rng, shape)
        g = r['robust_central']
        if g:
            n, d = np.array(g['normal']), g['d']
            sel = base & central & (np.abs(P @ n + d) < 0.03)
            prof = []
            for lo in np.arange(0.3, 1.8, 0.1):
                m = sel & (P[:, 0] >= lo) & (P[:, 0] < lo + 0.1)
                if m.sum() > 100:
                    prof.append([round(float(lo + 0.05), 2), round(float(np.median(P[m] @ n + d) * 1000), 1), int(m.sum())])
            r['residual_by_x_mm'] = prof
        for label, part in (('first_third', stack[:len(stack) // 3]), ('last_third', stack[-(len(stack) // 3):])):
            m2 = median_depth(part); P2, z2, u2, v2 = points(m2, info, T)
            s2 = (v2 >= m2.shape[0] * 0.5) & (P2[:, 0] > 0.25) & (P2[:, 0] < 1.8) & (np.abs(P2[:, 1]) < 0.30)
            r[label] = fit(P2, z2, u2, v2, s2, 'robust', np.random.default_rng(1), shape)
        res[name] = r
        show = lambda k: '-' if not r.get(k) else '%.2f° h%.1f rms%.1f f%.2f' % (r[k]['pitch'], r[k]['height'] * 1000, r[k]['rms_mm'], r[k]['frac'])
        print('== %s %s frames %d (%.0f s) fx %.1f cy %.1f 하반부 유효 %.2f' % (name, frame, total, dur, info.k[0], info.k[5], r['valid_lower']))
        print('   loose30_all %s | mid8_all %s | mid8_central %s' % (show('loose30_all'), show('mid8_all'), show('mid8_central')))
        print('   robust_central %s (roll %s) | near %s | mid %s | far %s' % (show('robust_central'), g and g['roll'], show('robust_near'), show('robust_mid'), show('robust_far')))
        print('   left %s | right %s | 처음 1/3 %s | 마지막 1/3 %s' % (show('robust_left'), show('robust_right'), show('first_third'), show('last_third')))
        if g: print('   잔차[mm]/x:', ' '.join('%.2f:%+.1f' % (a, b) for a, b, _ in r['residual_by_x_mm']))
    out.write_text(json.dumps(res, indent=1))


if __name__ == '__main__':
    main()
