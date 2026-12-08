#!/usr/bin/env python3
"""주행 기록에서 이동량 추정원 비교(읽기 전용, 노트북, 오프라인). 사용(ROS source 뒤):
  python3 -s -B tools/compare_odom.py <bag 폴더> --out <새 결과.json> [--reference 기준값.csv] [--no-vo] [--camera-height m --camera-pitch-deg °]

추정원: 바퀴 /odom, LiDAR 정합 /odometry/lidar_odom, /odom_nav2, EKF /odometry/filtered(있으면), IMU 자이로 적분(yaw만),
        RGB-D VO(이웃 프레임 누적; 색상 + 압축 Depth ldc 또는 원본 Depth), 깊이 없는 VO 회전.
주의: path_m(걸어온 길이)은 표본마다의 흔들림이 쌓인다(11-30 정지 20 s에서 LiDAR 정합 path 0.61 m, 직선 거리 0.001 m).
      거리 비교는 distance_m(직선)과 짧은 구간으로 한다.
원칙: **빈 구간을 채우지 않는다.** 표본이 없거나 공백이 있으면 그 추정원은 partial 이고, VO lost 구간의 이동은 0 이 아니라 '모름'이다.
      기준값(CSV)이 없으면 어느 쪽이 맞는지 판정하지 않는다(추정원끼리의 차이만).
기준값 CSV 머리: segment,start_epoch,end_epoch,kind,distance_m,yaw_deg,distance_unc_m,yaw_unc_deg,method,who
  distance_m = 시작·끝 위치의 직선 거리, yaw_deg = 끝 방향 − 시작 방향(왼쪽 +, 360° 넘으면 누적값). 모르면 빈 칸."""
import argparse
import csv
import glob
import json
import math
import sqlite3
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'vo'))
sys.path.insert(0, str(ROOT / 'vendor'))
sys.path.insert(0, str(ROOT.parent / 'd20_terrain_trav_20261201_C6t1' / 'terrain'))
sys.path.insert(0, str(ROOT.parent / 'd20_terrain_trav_20261201_C6t1' / 'tools'))
import calibrate_bag as CB          # noqa: E402  (TF 사슬 계산, 읽기만)
import geometry as G                # noqa: E402

ODOMS = {'wheel_odom': '/odom', 'lidar_odom': '/odometry/lidar_odom', 'odom_nav2': '/odom_nav2', 'ekf': '/odometry/filtered'}
COLOR, LDC, RAW, CINFO, DINFO = ('/camera/color/image_raw/compressed', '/camera/depth/ldc', '/camera/depth/image_raw',
                                 '/camera/color/camera_info', '/camera/depth/camera_info')
PAIR_S = 0.017


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class Bag:
    def __init__(self, path):
        self.dbs = [sqlite3.connect('file:%s?mode=ro&immutable=1' % d, uri=True) for d in sorted(glob.glob(path.rstrip('/') + '/*.db3'))]
        if not self.dbs:
            raise SystemExit('입력 오류: *.db3 없음')

    def rows(self, topic, what='data'):
        for c in self.dbs:
            t = c.execute('select id from topics where name=?', (topic,)).fetchone()
            if t:
                yield from ((c, r) for r in c.execute('select id, %s from messages where topic_id=? order by timestamp' % what, (t[0],)))

    def read(self, topic, cls, limit=None):
        from rclpy.serialization import deserialize_message
        out = []
        for _, (_, data) in self.rows(topic):
            out.append(deserialize_message(data, cls))
            if limit and len(out) >= limit:
                break
        return out

    def index(self, topic):
        """(header.stamp, 연결, 행 번호) — 영상은 필요할 때만 읽는다."""
        out = []
        for c in self.dbs:
            t = c.execute('select id from topics where name=?', (topic,)).fetchone()
            if t:
                for rid, head in c.execute('select id, substr(data,1,12) from messages where topic_id=?', (t[0],)):
                    out.append((int.from_bytes(head[4:8], 'little', signed=True) + int.from_bytes(head[8:12], 'little') * 1e-9, c, rid))
        return sorted(out, key=lambda e: e[0])

    @staticmethod
    def load(entry, cls):
        from rclpy.serialization import deserialize_message
        return deserialize_message(entry[1].execute('select data from messages where id=?', (entry[2],)).fetchone()[0], cls)


def odom_series(bag, topic):
    from nav_msgs.msg import Odometry
    rows = []
    for m in bag.read(topic, Odometry):
        q, p, v = m.pose.pose.orientation, m.pose.pose.position, m.twist.twist
        rows.append((stamp(m), p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                     math.hypot(v.linear.x, v.linear.y), v.angular.z))
    return np.array(sorted(rows)) if rows else np.zeros((0, 6))


def odom_segment(s, a, b, edge=0.2, max_gap=0.5):
    if len(s) == 0:
        return {'status': 'MISSING'}
    sel = s[(s[:, 0] >= a - 1e-6) & (s[:, 0] <= b + 1e-6)]
    if len(sel) < 2:
        return {'status': 'MISSING'}
    gaps = np.diff(sel[:, 0])
    partial = sel[0, 0] - a > edge or b - sel[-1, 0] > edge or gaps.max() > max_gap
    d = np.diff(sel[:, 1:3], axis=0)
    dyaw = np.angle(np.exp(1j * np.diff(sel[:, 3])))
    return {'status': 'PARTIAL' if partial else 'OK', 'samples': int(len(sel)), 'max_gap_s': round(float(gaps.max()), 3),
            'distance_m': round(float(np.linalg.norm(sel[-1, 1:3] - sel[0, 1:3])), 4),
            'path_m': round(float(np.linalg.norm(d, axis=1).sum()), 4), 'yaw_deg': round(math.degrees(float(dyaw.sum())), 3),
            'max_step_m': round(float(np.linalg.norm(d, axis=1).max()), 4)}


def imu_series(bag):
    from sensor_msgs.msg import Imu
    r = [(stamp(m), m.angular_velocity.z) for m in bag.read('/imu', Imu)]
    return np.array(sorted(r)) if r else np.zeros((0, 2))


def still_bias(imu, wheel):
    """바퀴 odom 이 정지라고 하는 시간의 자이로 z 중앙값(1 s 이상 있을 때). 바퀴 정지 ≠ 확실한 정지라는 한계."""
    if len(imu) == 0 or len(wheel) == 0:
        return 0.0, 'NO_BIAS_ESTIMATE'
    i = np.clip(np.searchsorted(wheel[:, 0], imu[:, 0]), 0, len(wheel) - 1)
    still = (np.abs(wheel[i, 4]) < 0.005) & (np.abs(wheel[i, 5]) < 0.005) & (np.abs(wheel[i, 0] - imu[:, 0]) < 0.2)
    if still.sum() < 100:
        return 0.0, 'NO_BIAS_ESTIMATE'
    return float(np.median(imu[still, 1])), 'FROM_WHEEL_STILL(%d samples)' % int(still.sum())


def imu_segment(imu, bias, a, b, max_gap=0.2):
    sel = imu[(imu[:, 0] >= a) & (imu[:, 0] <= b)] if len(imu) else imu
    if len(sel) < 2:
        return {'status': 'MISSING'}
    dt = np.diff(sel[:, 0])
    partial = sel[0, 0] - a > 0.2 or b - sel[-1, 0] > 0.2 or dt.max() > max_gap
    w = 0.5 * (sel[1:, 1] + sel[:-1, 1]) - bias
    use = dt <= max_gap
    return {'status': 'PARTIAL' if partial else 'OK', 'yaw_deg': round(math.degrees(float((w * dt)[use].sum())), 3),
            'covered_s': round(float(dt[use].sum()), 2), 'max_gap_s': round(float(dt.max()), 3)}


class VisualSource:
    def __init__(self, bag, a):
        import cv2
        from sensor_msgs.msg import CameraInfo
        from tf2_msgs.msg import TFMessage
        import rgbd_vo as V
        self.cv2, self.V, self.reason = cv2, V, None
        self.color = bag.index(COLOR)
        self.depth_topic = LDC if bag.index(LDC) else RAW
        self.depth = bag.index(self.depth_topic)
        infos = bag.read(CINFO, CameraInfo, 1) or bag.read(DINFO, CameraInfo, 1)
        self.info_source = CINFO if bag.read(CINFO, CameraInfo, 1) else DINFO + ' (색상 CameraInfo 없음: 정합 Depth 것 사용)'
        tf = {}
        for name in ('/tf_static', '/tf'):
            for m in bag.read(name, TFMessage, 400):
                for x in m.transforms:
                    tf[x.child_frame_id] = (x.header.frame_id, CB.quat_matrix(x.transform.rotation, x.transform.translation))
        if not self.color or not self.depth or not infos:
            self.reason = 'NO_COLOR_DEPTH_OR_CAMERA_INFO'
            return
        k = infos[0].k
        self.K = np.array([[k[0], 0, k[2]], [0, k[4], k[5]], [0, 0, 1.0]])
        try:
            self.T = CB.chain(tf, infos[0].header.frame_id, 'base_footprint')
        except KeyError as exc:
            self.reason = 'TF_CHAIN_MISSING:%s' % exc
            return
        self.mount = 'TF'
        if a.camera_height is not None and a.camera_pitch_deg is not None:
            # 지정값은 camera_link 기준이 아니라 광학 축 기준이다. 방위·x·y 는 TF 를 유지한다
            self.T = self.T.copy()
            self.T[:3, :3] = G.optical_to_base(math.radians(a.camera_pitch_deg), 0.0)
            self.T[2, 3] = a.camera_height
            self.mount = 'override(height %.3f, optical pitch %.2f)' % (a.camera_height, a.camera_pitch_deg)
        self.dstamps = np.array([d[0] for d in self.depth])

    def frame(self, entry, p):
        from sensor_msgs.msg import CompressedImage, Image
        k = int(np.argmin(np.abs(self.dstamps - entry[0])))
        if abs(self.dstamps[k] - entry[0]) > PAIR_S:
            return None
        gray = self.cv2.imdecode(np.frombuffer(bytes(Bag.load(entry, CompressedImage).data), np.uint8), self.cv2.IMREAD_GRAYSCALE)
        if self.depth_topic == LDC:
            import depthcodec
            im = depthcodec.decode(bytes(Bag.load(self.depth[k], CompressedImage).data))
        else:
            im = Bag.load(self.depth[k], Image)
        if gray is None or (im.height, im.width) != gray.shape or im.encoding not in ('16UC1', 'mono16'):
            return None
        d = np.frombuffer(bytes(im.data), np.uint16).reshape(im.height, im.step // 2)[:, :im.width].astype(np.float32) * 1e-3
        d[d <= 0] = np.nan
        return self.V.Frame(gray, d, self.K, p)

    def segment(self, a, b):
        if self.reason:
            return {'status': 'MISSING', 'reason': self.reason}, {'status': 'MISSING', 'reason': self.reason}
        V, p = self.V, self.V.Params()
        sel = [e for e in self.color if a - 1e-6 <= e[0] <= b + 1e-6]
        if len(sel) < 2:
            return {'status': 'MISSING'}, {'status': 'MISSING'}
        pose, prev, prev_t = np.eye(4), None, None
        path = yaw = ryaw = cov = rcov = 0.0
        n = lost = rlost = unpaired = broken = 0
        reasons = {}
        for e in sel:
            f = self.frame(e, p)
            if f is None:
                unpaired += 1                     # 이 장만 건너뛰고 다음 장을 앞의 유효한 장과 잇는다(구간을 버리지 않는다)
                continue
            if prev is not None and e[0] - prev_t > 0.2:
                broken += 1                       # 0.2 s 넘게 빈 곳의 이동은 모른다
            if prev is not None and 0 < e[0] - prev_t <= 0.2:
                n += 1
                r = V.estimate(prev, f, self.T, p)
                reasons[r['reason']] = reasons.get(r['reason'], 0) + 1
                if r['lost']:
                    lost += 1
                else:
                    q = r['planar']
                    pose = pose @ V.base_pose(q['x'], q['y'], q['yaw'])
                    path += math.hypot(q['x'], q['y']); yaw += q['yaw']; cov += e[0] - prev_t
                rr = V.estimate_rotation(prev, f, self.T, p)
                if rr['lost']:
                    rlost += 1
                else:
                    ryaw += rr['yaw']; rcov += e[0] - prev_t
            prev, prev_t = f, e[0]
        span = b - a
        common = {'pairs': n, 'unpaired_or_unreadable': unpaired, 'time_gaps_over_0.2s': broken}
        full = cov >= span - 0.3 and lost == 0 and broken == 0
        rfull = rcov >= span - 0.3 and rlost == 0 and broken == 0
        vo = dict(common, status='OK' if full else 'PARTIAL', lost=lost, reasons=reasons, covered_s=round(cov, 2),
                  covered_fraction=round(cov / span, 3), path_m_covered_only=round(path, 4), yaw_deg_covered_only=round(math.degrees(yaw), 3),
                  distance_m=round(float(math.hypot(pose[0, 3], pose[1, 3])), 4) if full else None,
                  yaw_deg=round(math.degrees(yaw), 3) if full else None)
        rot = dict(common, status='OK' if rfull else 'PARTIAL', lost=rlost, covered_s=round(rcov, 2), covered_fraction=round(rcov / span, 3),
                   yaw_deg_covered_only=round(math.degrees(ryaw), 3), yaw_deg=round(math.degrees(ryaw), 3) if rfull else None)
        return vo, rot


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--out', required=True)
    ap.add_argument('--reference')
    ap.add_argument('--no-vo', action='store_true')
    ap.add_argument('--camera-height', type=float)
    ap.add_argument('--camera-pitch-deg', type=float)
    a = ap.parse_args()
    if Path(a.out).exists():
        raise SystemExit('이미 있음(덮어쓰지 않음): ' + a.out)
    bag = Bag(a.bag)
    series = {k: odom_series(bag, t) for k, t in ODOMS.items()}
    imu = imu_series(bag)
    bias, bias_note = still_bias(imu, series['wheel_odom'])
    segments = []
    if a.reference:
        for row in csv.DictReader(open(a.reference, encoding='utf-8')):
            num = lambda k: None if not (row.get(k) or '').strip() else float(row[k])
            segments.append({'segment': row['segment'], 'a': float(row['start_epoch']), 'b': float(row['end_epoch']), 'kind': row.get('kind'),
                             'reference': {k: num(k) for k in ('distance_m', 'yaw_deg', 'distance_unc_m', 'yaw_unc_deg')},
                             'method': row.get('method'), 'who': row.get('who')})
    else:
        have = [s for s in series.values() if len(s)]
        if not have:
            raise SystemExit('odometry 가 하나도 없고 기준값 CSV 도 없다')
        segments.append({'segment': 'whole_overlap', 'a': max(s[0, 0] for s in have), 'b': min(s[-1, 0] for s in have), 'kind': None, 'reference': None})
    visual = None if a.no_vo else VisualSource(bag, a)
    rep = {'bag': a.bag, 'imu_bias_rad_s': round(bias, 6), 'imu_bias_note': bias_note, 'segments': [],
           'vo': None if visual is None else {'reason': visual.reason, 'depth': getattr(visual, 'depth_topic', None),
                                               'camera_info': getattr(visual, 'info_source', None), 'mount': getattr(visual, 'mount', None)}}
    for seg in segments:
        a_, b_ = seg['a'], seg['b']
        est = {k: odom_segment(s, a_, b_) for k, s in series.items()}
        est['imu_gyro'] = imu_segment(imu, bias, a_, b_)
        if visual is not None:
            est['vo_rgbd'], est['vo_rotation_only'] = visual.segment(a_, b_)
        ref = seg.get('reference')
        if ref:
            for e in est.values():
                if e.get('status') == 'OK':
                    if ref['distance_m'] is not None and e.get('distance_m') is not None:
                        e['distance_error_m'] = round(e['distance_m'] - ref['distance_m'], 4)
                    if ref['yaw_deg'] is not None and e.get('yaw_deg') is not None:
                        e['yaw_error_deg'] = round(e['yaw_deg'] - ref['yaw_deg'], 3)
        rep['segments'].append(dict(seg, duration_s=round(b_ - a_, 2), estimates=est))
    with open(a.out, 'x') as f:
        json.dump(rep, f, indent=1, ensure_ascii=False)
    print('imu bias %.5f rad/s %s | vo %s' % (bias, bias_note, rep['vo']))
    for s in rep['segments']:
        print('== %s %.1f s %s ref=%s' % (s['segment'], s['duration_s'], s.get('kind'), s.get('reference')))
        for k, e in s['estimates'].items():
            print('  %-17s %-8s dist=%s path=%s yaw=%s %s' % (k, e['status'], e.get('distance_m'), e.get('path_m', e.get('path_m_covered_only')),
                                                            e.get('yaw_deg', e.get('yaw_deg_covered_only')),
                                                            '' if 'covered_fraction' not in e else 'covered=%s' % e['covered_fraction']))


if __name__ == '__main__':
    main()
