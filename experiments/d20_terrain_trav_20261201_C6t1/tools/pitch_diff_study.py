#!/usr/bin/env python3
"""실차 정지 기록 간 pitch 추정 차(1.8°/2.8°)의 원인 조사. 읽기 전용. 사용(ROS source 뒤): python3 -s -B tools/pitch_diff_study.py <run_id>

보는 것: ① 거리 구간별 평면 맞춤의 pitch(거리 비선형·보이는 구간 차이) ② 전역 평면에 대한 거리별 잔차·산포(휨·잡음)
③ 좌우 절반의 평면(바닥·정합 불균일) ④ 기록 중 이동(odom TF) ⑤ Depth 원본 + CameraInfo 역투영과 PointCloud의 일치
⑥ 주점(cy) 1 px 가 pitch에 주는 영향. 어떤 값도 적용하지 않는다."""
import json
import math
import sqlite3
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain'))
sys.path.insert(0, str(ROOT / 'tools'))
import calibrate as C                             # noqa: E402
import calibrate_bag as CB                        # noqa: E402
import geometry as G                              # noqa: E402
from run_real_bags import BAGS                    # noqa: E402

FLAT = ('flat_1127_a', 'flat_1127_b', 'f5depth_1130')


def to_depth(im):
    d = np.frombuffer(bytes(im.data), np.uint16).reshape(im.height, im.width) * 1e-3
    return np.where(d > 0, d, np.nan)


def link_angles(tf, frame, pitch, roll, h):
    """optical 추정 → camera_link 기준 (pitch, roll, 바닥 위 높이). calibrate_bag과 같은 식."""
    link_opt = CB.chain(tf, frame, 'camera_link')
    yaw = math.atan2(link_opt[1, 2], link_opt[0, 2])
    r_link = G.optical_to_base(pitch, roll, yaw) @ link_opt[:3, :3].T
    return (math.degrees(-math.asin(max(-1.0, min(1.0, r_link[2, 0])))), math.degrees(math.atan2(r_link[2, 1], r_link[2, 2])),
            h - float((r_link @ link_opt[:3, 3])[2]))


def plane(pts, tf, frame, rng):
    p = C.CalParams()
    if len(pts) < 600:
        return {'points': int(len(pts))}
    fit = C.ransac_plane(pts, p, rng)
    if fit is None:
        return {'points': int(len(pts)), 'fit': None}
    n, h, inl = fit
    pitch, roll = C.angles_from_normal(n)
    lp, lr, lh = link_angles(tf, frame, pitch, roll, h)
    return {'points': int(len(pts)), 'inlier_frac': round(float(inl.mean()), 3), 'rms_mm': round(1000 * float(np.sqrt(np.mean((pts[inl] @ n + h) ** 2))), 2),
            'optical_pitch_deg': round(math.degrees(pitch), 3), 'optical_roll_deg': round(math.degrees(roll), 3), 'optical_h_m': round(h, 4),
            'link_pitch_deg': round(lp, 3), 'link_roll_deg': round(lr, 3), 'link_h_m': round(lh, 4), '_n': n, '_h': h}


def strip(d):
    return {k: v for k, v in d.items() if not k.startswith('_')}


def deproject(d, k, step=2, v_from=0.5):
    h, w = d.shape
    v0 = int(h * v_from)
    v, u = np.mgrid[v0:h:step, 0:w:step]
    z = d[v0::step, ::step]
    ok = np.isfinite(z) & (z >= 0.25) & (z <= 2.5)
    z, u, v = z[ok], u[ok], v[ok]
    return np.stack(((u - k['cx']) / k['fx'] * z, (v - k['cy']) / k['fy'] * z, z), 1)


def pointcloud_check(path, depth_by_stamp, k, n=5):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    import glob
    out = []
    for db in sorted(glob.glob(str(Path(path) / '*.db3'))):
        c = sqlite3.connect('file:%s?mode=ro&immutable=1' % db, uri=True)
        t = dict((nm, i) for i, nm in c.execute('select id,name from topics'))
        if '/camera/depth/points' not in t:
            continue
        ids = [r[0] for r in c.execute('select id from messages where topic_id=? order by timestamp', (t['/camera/depth/points'],))]
        for i in ids:
            if len(out) >= n:
                break
            m = deserialize_message(c.execute('select data from messages where id=?', (i,)).fetchone()[0], PointCloud2)
            key = (m.header.stamp.sec, m.header.stamp.nanosec)
            if key not in depth_by_stamp:
                continue
            d = depth_by_stamp[key]
            raw = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3].astype(float)
            r = {'organized': [m.width, m.height], 'frame': m.header.frame_id, 'points': int(len(raw))}
            fin = np.isfinite(raw).all(1) & (raw[:, 2] > 0)
            r['valid_points'] = int(fin.sum())
            r['depth_valid_pixels'] = int(np.isfinite(d).sum())
            if m.width * m.height == d.size and m.height == d.shape[0]:
                v, u = np.mgrid[0:d.shape[0], 0:d.shape[1]]
                both = fin & np.isfinite(d.ravel())
                x, y, z = raw[both].T
                du = x / z * k['fx'] + k['cx'] - u.ravel()[both]
                dv = y / z * k['fy'] + k['cy'] - v.ravel()[both]
                dz = z - d.ravel()[both]
                r.update(compared=int(both.sum()), du_px_median=round(float(np.median(du)), 4), dv_px_median=round(float(np.median(dv)), 4),
                         du_px_p99abs=round(float(np.percentile(np.abs(du), 99)), 4), dv_px_p99abs=round(float(np.percentile(np.abs(dv), 99)), 4),
                         dz_mm_p99abs=round(1000 * float(np.percentile(np.abs(dz), 99)), 4))
            else:
                # 비조직 점군: u,v로 되돌려 정수 화소와의 차와 같은 화소의 깊이 차를 본다
                x, y, z = raw[fin].T
                uf, vf = x / z * k['fx'] + k['cx'], y / z * k['fy'] + k['cy']
                ui, vi = np.round(uf).astype(int), np.round(vf).astype(int)
                inb = (ui >= 0) & (ui < d.shape[1]) & (vi >= 0) & (vi < d.shape[0])
                dz = z[inb] - d[vi[inb], ui[inb]]
                dz = dz[np.isfinite(dz)]
                r.update(compared=int(len(dz)), u_frac_p99=round(float(np.percentile(np.abs(uf - ui), 99)), 4),
                         v_frac_p99=round(float(np.percentile(np.abs(vf - vi), 99)), 4), dz_mm_p99abs=round(1000 * float(np.percentile(np.abs(dz), 99)), 4))
            out.append(r)
        c.close()
    return out


def motion(path):
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    import glob
    xs = []
    for db in sorted(glob.glob(str(Path(path) / '*.db3'))):
        c = sqlite3.connect('file:%s?mode=ro&immutable=1' % db, uri=True)
        t = dict((nm, i) for i, nm in c.execute('select id,name from topics'))
        if '/tf' in t:
            for (data,) in c.execute('select data from messages where topic_id=? order by timestamp', (t['/tf'],)):
                for x in deserialize_message(data, TFMessage).transforms:
                    if x.child_frame_id == 'base_footprint' and x.header.frame_id.endswith('odom'):
                        v, q = x.transform.translation, x.transform.rotation
                        xs.append((v.x, v.y, 2 * math.atan2(q.z, q.w)))
        c.close()
    if not xs:
        return {'odom_tf_samples': 0, 'note': '정지 여부를 확인할 자료 없음'}
    a = np.array(xs)
    return {'odom_tf_samples': len(a), 'x_range_m': round(float(np.ptp(a[:, 0])), 4), 'y_range_m': round(float(np.ptp(a[:, 1])), 4),
            'yaw_range_deg': round(math.degrees(float(np.ptp(np.unwrap(a[:, 2])))), 3), 'note': '바퀴/융합 odom 추정값. 실제 정지의 독립 증거는 아님'}


def main():
    out = ROOT / 'runs' / sys.argv[1]
    out.mkdir(exist_ok=False)
    res = {}
    medians = {}
    for name in FLAT:
        rng = np.random.default_rng(0)
        depths, info, tf, _, _ = CB.read_bag(BAGS[name], 60)
        k = dict(fx=info.k[0], fy=info.k[4], cx=info.k[2], cy=info.k[5])
        frame = depths[0].header.frame_id
        stack = np.stack([to_depth(im) for im in depths])
        valid = np.isfinite(stack)
        with np.errstate(all='ignore'):
            med = np.where(valid.mean(0) >= 0.5, np.nanmedian(np.where(valid, stack, np.nan), 0), np.nan)
        medians[name] = med
        e = {'frames': len(depths), 'frame': frame, 'k': k, 'motion': motion(BAGS[name]),
             'valid_frac_by_row_band': {'%d-%d' % (r, r + 50): round(float(valid[:, r:r + 50].mean()), 3) for r in range(0, med.shape[0], 50)}}
        pts = deproject(med, k)
        glob_fit = plane(pts[pts[:, 2] <= 1.8], tf, frame, rng)
        e['global_to_1.8m'] = strip(glob_fit)
        e['by_distance_window'] = {}
        for lo, hi in ((0.35, 0.8), (0.45, 1.0), (0.6, 1.2), (0.8, 1.5), (1.0, 1.9), (0.5, 1.2), (0.45, 1.4)):
            e['by_distance_window']['%.2f-%.2f' % (lo, hi)] = strip(plane(pts[(pts[:, 2] >= lo) & (pts[:, 2] < hi)], tf, frame, rng))
        e['left_right'] = {'left': strip(plane(pts[(pts[:, 0] < -0.03) & (pts[:, 2] <= 1.5)], tf, frame, rng)),
                           'right': strip(plane(pts[(pts[:, 0] > 0.03) & (pts[:, 2] <= 1.5)], tf, frame, rng))}
        # 거리별 잔차(전역 평면 기준). 부호 +: 평면보다 위(카메라 쪽)
        n, h = glob_fit['_n'], glob_fit['_h']
        r = pts @ n + h
        prof = []
        for lo in np.arange(0.35, 2.0, 0.1):
            s = (pts[:, 2] >= lo) & (pts[:, 2] < lo + 0.1) & (np.abs(r) < 0.03)
            if s.sum() >= 100:
                q = r[s]
                prof.append({'z_m': round(float(lo), 2), 'n': int(s.sum()), 'median_mm': round(1000 * float(np.median(q)), 2),
                             'robust_sigma_mm': round(1000 * 1.4826 * float(np.median(np.abs(q - np.median(q)))), 2)})
        e['residual_vs_distance'] = prof
        # 한 장(시간 중앙값 아님)의 잡음: 처음 10장의 거리별 산포
        noise = []
        for lo in (0.45, 0.65, 0.85, 1.05, 1.25, 1.45):
            vals = []
            for im in stack[:10]:
                q = deproject(im, k)
                s = (q[:, 2] >= lo) & (q[:, 2] < lo + 0.2)
                rr = q[s] @ n + h
                rr = rr[np.abs(rr) < 0.05]
                if len(rr) >= 100:
                    vals.append((1.4826 * np.median(np.abs(rr - np.median(rr))), np.percentile(np.abs(rr - np.median(rr)), 99)))
            if vals:
                v = np.array(vals)
                noise.append({'z_m': lo, 'single_frame_sigma_mm': round(1000 * float(v[:, 0].mean()), 2), 'p99_abs_mm': round(1000 * float(v[:, 1].mean()), 2)})
        e['single_frame_height_noise'] = noise
        k2 = dict(k, cy=k['cy'] + 5.0)
        p2 = plane(deproject(med, k2)[lambda q: q[:, 2] <= 1.8] if False else deproject(med, k2), tf, frame, np.random.default_rng(0))
        e['pitch_sensitivity_deg_per_px_cy'] = round((p2['optical_pitch_deg'] - plane(pts, tf, frame, np.random.default_rng(0))['optical_pitch_deg']) / 5.0, 4)
        tfq = CB.chain(tf, frame, 'camera_link')
        e['tf_optical_axis_in_camera_link_pitch_yaw_deg'] = [round(math.degrees(-math.asin(float(tfq[2, 2]))), 3),
                                                            round(math.degrees(math.atan2(tfq[1, 2], tfq[0, 2])), 3)]
        # PointCloud 교차 확인
        from rclpy.serialization import deserialize_message  # noqa: F401
        stamps = {(im.header.stamp.sec, im.header.stamp.nanosec): to_depth(im) for im in depths}
        e['pointcloud_vs_depth'] = pointcloud_check(BAGS[name], stamps, k)
        res[name] = e
        print(name, 'done', flush=True)
    a, b = medians['flat_1127_a'], medians['flat_1127_b']
    both = np.isfinite(a) & np.isfinite(b) & (a < 1.8)
    res['flat_1127_a_vs_b_median_depth_diff_mm'] = {'pixels': int(both.sum()), 'median_abs': round(1000 * float(np.median(np.abs(a[both] - b[both]))), 2),
                                                    'p95_abs': round(1000 * float(np.percentile(np.abs(a[both] - b[both]), 95)), 2)}
    (out / 'results.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print(json.dumps(res, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
