#!/usr/bin/env python3
"""정지 상태 rosbag2(sqlite3) → 카메라 높이·pitch·roll 추정과 신뢰도(오프라인, 읽기 전용). LIMO에서 실행하는 도구가 아니다.

사용(ROS Humble source 뒤):
  python3 -s -B tools/calibrate_bag.py <bag 폴더> [--out 결과.json] [--measured 0.19 0.18 0.20] [--imu-to-base IDENTITY]
출력: 판정(CANDIDATE/SUSPECT/REJECTED), 추정 높이·pitch·roll, 프레임 간 표준편차, 평면 잔차, 기록의 TF와의 차, 실측 범위와의 비교.
  종료값 0 CANDIDATE, 3 SUSPECT, 4 REJECTED, 2 입력 오류. **어떤 값도 적용하지 않는다.**
bag은 sqlite를 immutable 읽기 전용으로 연다(bag 폴더에 아무것도 만들지 않는다).
전제: 로봇 정지, 앞 바닥이 비어 있고 평평함. Depth 거리 척도 오차는 바닥만으로 알 수 없다(h가 같은 비율로 틀린다).
"""
import argparse
import glob
import json
import math
import sqlite3
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'terrain'))
import calibrate as C                                       # noqa: E402
import geometry as G                                        # noqa: E402


def quat_matrix(q, t):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [t.x, t.y, t.z]
    return m


def read_bag(path, max_frames=120, depth_topic='/camera/depth/image_raw', info_topic='/camera/depth/camera_info'):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, Image, Imu
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage
    dbs = sorted(glob.glob(str(Path(path) / '*.db3')))
    if not dbs:
        raise SystemExit('입력 오류: *.db3 없음 ' + str(path))
    depths, info, tf, imu, odom = [], None, {}, [], []
    for db in dbs:
        c = sqlite3.connect('file:%s?mode=ro&immutable=1' % db, uri=True)
        t = dict((n, i) for i, n in c.execute('select id,name from topics'))
        for name in ('/tf_static', '/tf'):
            if name in t:
                for (data,) in c.execute('select data from messages where topic_id=? order by timestamp limit 400', (t[name],)):
                    for x in deserialize_message(data, TFMessage).transforms:
                        tf[x.child_frame_id] = (x.header.frame_id, quat_matrix(x.transform.rotation, x.transform.translation))
        if info is None and info_topic in t:
            row = c.execute('select data from messages where topic_id=? limit 1', (t[info_topic],)).fetchone()
            info = deserialize_message(row[0], CameraInfo) if row else None
        if depth_topic in t:
            ids = [r[0] for r in c.execute('select id from messages where topic_id=? order by timestamp', (t[depth_topic],))]
            step = max(1, len(ids) // max_frames)
            for i in ids[::step][:max_frames - len(depths)]:
                depths.append(deserialize_message(c.execute('select data from messages where id=?', (i,)).fetchone()[0], Image))
        if '/imu' in t:
            for (data,) in c.execute('select data from messages where topic_id=? order by timestamp', (t['/imu'],)):
                imu.append(deserialize_message(data, Imu))
        if '/odom' in t:
            for (data,) in c.execute('select data from messages where topic_id=? order by timestamp', (t['/odom'],)):
                o = deserialize_message(data, Odometry)
                odom.append((math.hypot(o.twist.twist.linear.x, o.twist.twist.linear.y), abs(o.twist.twist.angular.z)))
        c.close()
    return depths, info, tf, imu, odom


def chain(tf, frame, stop):
    m = np.eye(4)
    seen = 0
    while frame != stop:
        parent, t = tf[frame]
        m, frame = t @ m, parent
        seen += 1
        if seen > 30:
            raise KeyError('TF loop')
    return m


WINDOWS = {'near_0.35_0.80': (0.35, 0.80), 'mid_0.60_1.20': (0.60, 1.20), 'far_0.80_1.50': (0.80, 1.50)}
MAX_WINDOW_SPREAD_DEG = 0.5      # 근거리 바닥 검사 한도(1°)의 절반. 이보다 크면 한 번의 바닥 맞춤을 그 정밀도로 믿을 수 없다


def window_check(depths, intr, p, rng):
    """[r3] 같은 기록에서 거리 구간·좌우를 나눠 평면을 다시 맞춘다. 프레임 간 표준편차는 바닥 휨·센서 거리 왜곡을 드러내지 못한다.

    입력은 앞 40장의 화소별 시간 중앙값. 점이 모자란 구간은 결과에 넣지 않는다."""
    stack = np.stack(depths[:40])
    ok = np.isfinite(stack)
    srt = np.sort(np.where(ok, stack, np.inf), axis=0)
    c = ok.sum(0)
    med = np.take_along_axis(srt, (np.maximum(c, 1) // 2)[None], 0)[0]
    med = np.where(c >= max(1, len(stack) // 2), med, np.nan)
    h, w = med.shape
    v, u = np.mgrid[h // 2:h:2, 0:w:2]
    z = med[h // 2::2, ::2]
    good = np.isfinite(z) & (z >= 0.25) & (z <= 1.8)
    z, u, v = z[good], u[good], v[good]
    pts = np.stack(((u - intr['cx']) / intr['fx'] * z, (v - intr['cy']) / intr['fy'] * z, z), 1)
    parts = {k: (pts[:, 2] >= lo) & (pts[:, 2] < hi) for k, (lo, hi) in WINDOWS.items()}
    parts['left'] = (pts[:, 0] < -0.03) & (pts[:, 2] < 1.5)
    parts['right'] = (pts[:, 0] > 0.03) & (pts[:, 2] < 1.5)
    out = {}
    for name, sel in parts.items():
        if sel.sum() < 1000:
            continue
        fit = C.ransac_plane(pts[sel], p, rng)
        if fit is None:
            continue
        pitch, roll = C.angles_from_normal(fit[0])
        out[name] = {'points': int(sel.sum()), 'optical_pitch_deg': round(math.degrees(pitch), 3),
                     'optical_roll_deg': round(math.degrees(roll), 3), 'optical_height_m': round(fit[1], 4)}
    if len(out) < 2:
        return {'windows': out, 'pitch_spread_deg': None, 'roll_spread_deg': None, 'height_spread_m': None}
    sp = lambda k: float(np.ptp([e[k] for e in out.values()]))
    return {'windows': out, 'pitch_spread_deg': round(sp('optical_pitch_deg'), 3), 'roll_spread_deg': round(sp('optical_roll_deg'), 3),
            'height_spread_m': round(sp('optical_height_m'), 4)}


def run(path, measured=(0.19, 0.18, 0.20), max_frames=120):
    depths, info, tf, imu, odom = read_bag(path, max_frames)
    rep = {'bag': str(path), 'frames_read': len(depths), 'measured_height_m': {'initial': measured[0], 'range': measured[1:]},
           'applied': False, 'warnings': []}
    if info is None or not depths:
        rep.update(status='REJECTED', flags=['NO_DEPTH_OR_CAMERA_INFO'])
        return rep
    img0 = depths[0]
    rep['camera'] = {'frame': img0.header.frame_id, 'camera_info_frame': info.header.frame_id, 'size': [info.width, info.height],
                     'fx': info.k[0], 'fy': info.k[4], 'cx': info.k[2], 'cy': info.k[5], 'encoding': img0.encoding,
                     'distortion': list(info.d)}
    if any(abs(v) > 1e-9 for v in info.d):
        rep['warnings'].append('NONZERO_DISTORTION_IGNORED')
    if img0.encoding not in ('16UC1', 'mono16', '32FC1'):
        rep.update(status='REJECTED', flags=['UNSUPPORTED_ENCODING'])
        return rep
    intr = dict(fx=info.k[0], fy=info.k[4], cx=info.k[2], cy=info.k[5])
    p = C.CalParams(measured_height=measured[0], measured_min=measured[1], measured_max=measured[2])
    if len(depths) < p.min_frames:
        rep['warnings'].append('FEWER_FRAMES_THAN_REQUIRED')
    rng = np.random.default_rng(0)
    frames, valid, kept = [], [], []
    for im in depths:
        if im.encoding == '32FC1':
            d = np.frombuffer(bytes(im.data), np.float32).reshape(im.height, im.width).astype(float)
        else:
            d = np.frombuffer(bytes(im.data), np.uint16).reshape(im.height, im.width) * 1e-3
        d = np.where(d > 0, d, np.nan)
        valid.append(float(np.isfinite(d).mean()))
        if len(kept) < 40:
            kept.append(d)
        frames.append(C.estimate_frame(d, intr, p, rng))
    rep['depth_valid_fraction_median'] = round(float(np.median(valid)), 3)
    # 기록의 TF(지금 설정)
    nominal = None
    try:
        m = chain(tf, img0.header.frame_id, 'base_footprint')
        r = m[:3, :3]
        up_opt = r.T @ np.array([0.0, 0.0, 1.0])                # base의 위를 optical로 → TF가 말하는 장착 각도
        pitch, roll = C.angles_from_normal(up_opt)
        rep['tf'] = {'optical_origin_in_base_footprint_m': [round(float(v), 4) for v in m[:3, 3]],
                     'pitch_down_deg': round(math.degrees(pitch), 3), 'roll_deg': round(math.degrees(roll), 3),
                     'note': 'TF의 z는 base_footprint 기준이다. base_footprint가 바닥에 있지 않으면 바닥 위 높이와 다르다.'}
        nominal = {'height': measured[0], 'pitch': pitch, 'roll': roll, 'verified': False}
    except KeyError as exc:
        rep['warnings'].append('TF_CHAIN_MISSING:%s' % exc)
    if odom:
        moving = float(np.mean([(v > 0.02 or w > 0.05) for v, w in odom]))
        rep['odom_moving_fraction'] = round(moving, 3)
        if moving > 0.02:
            rep['warnings'].append('ROBOT_MOVED_DURING_RECORDING')
    else:
        rep['warnings'].append('NO_ODOM(stationary not verified)')
    up = None
    if imu:
        est = G.GravityEstimator()
        ups = []
        for m_ in imu:
            t = m_.header.stamp.sec + m_.header.stamp.nanosec * 1e-9
            a, w = m_.linear_acceleration, m_.angular_velocity
            u = est.update(t, (w.x, w.y, w.z), (a.x, a.y, a.z))
            if u is not None:
                ups.append(u)
        if ups:
            up = np.mean(ups, 0)
            up /= np.linalg.norm(up)
            rep['imu'] = {'up_in_imu_axes': [round(float(v), 5) for v in up], 'tilt_from_imu_z_deg': round(math.degrees(math.acos(up[2])), 3),
                          'assumption': 'imu_link 축이 base와 같다고 가정(URDF 회전 0, 실물 확인 안 됨)'}
        else:
            rep['warnings'].append('IMU_PRESENT_BUT_NOT_STATIONARY_LONG_ENOUGH')
    else:
        rep['warnings'].append('NO_IMU')
    res = C.combine(frames, p, nominal=nominal, gravity_up=up)
    res.pop('params', None)
    rep.update(res)
    wc = window_check(kept, intr, p, np.random.default_rng(1))
    rep['distance_window_check'] = wc
    spread = wc['pitch_spread_deg']
    if rep['status'] != 'REJECTED':
        if spread is None:
            rep['flags'].append('DISTANCE_WINDOW_CHECK_NOT_POSSIBLE(too little floor in separate windows)')
            rep['status'] = 'SUSPECT'
        elif spread > MAX_WINDOW_SPREAD_DEG or wc['roll_spread_deg'] > MAX_WINDOW_SPREAD_DEG:
            rep['flags'].append('ANGLE_DEPENDS_ON_FLOOR_REGION(pitch spread %.2f deg, roll spread %.2f deg: floor not flat or depth distortion)'
                                % (spread, wc['roll_spread_deg']))
            rep['status'] = 'SUSPECT'
    if 'imu' not in rep:
        rep['warnings'].append('ANGLE_UNCERTAINTY_NOT_COVERED_BY_FRAME_STD(see distance_window_check)')
    if rep.get('estimate') and 'tf' in rep:
        # [r2] 추정은 optical 축 기준이다. 현장 launch의 camera_z·camera_pitch(= camera_link)로 옮긴다. yaw는 TF 값을 그대로 둔다.
        try:
            link_opt = chain(tf, img0.header.frame_id, 'camera_link')
            base_link_pose = chain(tf, 'camera_link', 'base_footprint')
            e = rep['estimate']
            yaw_opt = math.atan2(link_opt[1, 2], link_opt[0, 2])          # camera_link 안에서 광축의 방위(약 0)
            r_base_opt = G.optical_to_base(math.radians(e['pitch_down_deg']), math.radians(e['roll_deg']), yaw_opt)
            r_link = r_base_opt @ link_opt[:3, :3].T
            z_link = e['height_m'] - float((r_link @ link_opt[:3, 3])[2])
            rep['camera_link_estimate'] = {
                'pitch_down_deg': round(math.degrees(-math.asin(max(-1.0, min(1.0, r_link[2, 0])))), 3),
                'roll_deg': round(math.degrees(math.atan2(r_link[2, 1], r_link[2, 2])), 3),
                'height_above_floor_m': round(z_link, 4),
                'current_tf_camera_link_z_in_base_footprint_m': round(float(base_link_pose[2, 3]), 4)}
        except KeyError as exc:
            rep['warnings'].append('CAMERA_LINK_CHAIN_MISSING:%s' % exc)
        z_tf = rep['tf']['optical_origin_in_base_footprint_m'][2]
        h = rep['estimate']['height_m']
        rep['floor_z_in_base_footprint_m'] = round(z_tf - h, 4)
        rep['tf_change_that_would_put_floor_at_zero'] = {
            'optical_z_m': round(h, 4), 'added_to_current_z_m': round(h - z_tf, 4), 'note': '사람 확인 전 적용 금지'}
    return rep


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('bag')
    ap.add_argument('--out')
    ap.add_argument('--measured', nargs=3, type=float, default=(0.19, 0.18, 0.20), metavar=('초기', '최소', '최대'))
    ap.add_argument('--max-frames', type=int, default=120)
    a = ap.parse_args()
    rep = run(a.bag, tuple(a.measured), a.max_frames)
    text = json.dumps(rep, indent=1, ensure_ascii=False, default=str)
    if a.out:
        with open(a.out, 'x') as f:                                # 덮어쓰지 않는다
            f.write(text + '\n')
    print(text)
    sys.exit({'CANDIDATE': 0, 'SUSPECT': 3, 'REJECTED': 4}[rep['status']])


if __name__ == '__main__':
    main()
