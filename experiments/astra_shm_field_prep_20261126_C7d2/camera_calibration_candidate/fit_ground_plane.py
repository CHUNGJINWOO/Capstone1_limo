#!/usr/bin/env python3
"""Depth 원본에서 *바닥(또는 케이스 윗면) 평면*을 추정해 카메라 높이·피치·롤 후보를 낸다(읽기 전용 분석, 센서·ROS 불필요 — 저장된 데이터만).
입력: --npz <파일>(depth 16UC1[mm] 2D 배열 'depth'와 3×3 'K') 또는 --bag <rosbag2 폴더>(/camera/depth/image_raw·/camera/depth/camera_info, 앞 N프레임 중앙값).
방법: 깊이 → 광학 프레임 점(x 오른쪽, y 아래, z 앞) → 관심영역(ROI)의 점에 RANSAC 평면 → 최소제곱 정제.
  평면 법선 n(카메라에서 평면 쪽, 즉 아래로 향하게)과 원점-평면 거리 h 를 얻는다. 중력(아래) 방향 g_c = n 이므로
    높이 h  = 카메라 광학 원점에서 평면까지의 거리 = camera_z 후보(평면이 바퀴 접지면일 때; base_footprint z=0)
    피치 p  = atan2(g_z, g_y)   (카메라가 앞쪽으로 숙이면 +, nose-down — launch camera_pitch 의 부호와 동일하게 정의)
    롤  r  = atan2(g_x, sqrt(g_y²+g_z²))
※ 평면이 *실제 바퀴가 닿는 면*일 때만 camera_z 로 쓸 수 있다(케이스 위에서 케이스 윗면이면 그 면 = 접지면). 케이스 높이와 방바닥을 혼동하지 않는다.
※ Depth 스케일 편향이 있으면 h 가 비례해서 틀린다(별도 알려진 거리 평판 대조 필요: compare_depth_distance.py)."""
import argparse, json, sys
import numpy as np

def depth_to_points(depth_m, K, roi, stride):
    h, w = depth_m.shape; v0, v1, u0, u1 = roi
    vs, us = np.mgrid[v0:v1:stride, u0:u1:stride]; z = depth_m[v0:v1:stride, u0:u1:stride]
    ok = np.isfinite(z) & (z > 0.15) & (z < 4.0)
    x = (us[ok] - K[0, 2]) * z[ok] / K[0, 0]; y = (vs[ok] - K[1, 2]) * z[ok] / K[1, 1]
    return np.column_stack([x, y, z[ok]])

def ransac_plane(P, iters=400, tol=0.01, rng=None):
    rng = rng or np.random.default_rng(0); best = None
    for _ in range(iters):
        s = P[rng.choice(len(P), 3, replace=False)]; n = np.cross(s[1] - s[0], s[2] - s[0]); nn = np.linalg.norm(n)
        if nn < 1e-9: continue
        n /= nn; d = -n @ s[0]; inl = np.abs(P @ n + d) < tol
        if best is None or inl.sum() > best[0].sum(): best = (inl, n, d)
    inl = best[0]; Q = P[inl]; c = Q.mean(0); u, s, vt = np.linalg.svd(Q - c); n = vt[2]; d = -n @ c   # 최소제곱 정제
    return n, d, inl

def angles_from_plane(n, d):
    if d > 0: n, d = -n, -d              # 평면 n·p + d = 0 에서 d < 0 이 되게 부호 정리 → 원점(카메라)이 음의 쪽, n 은 *카메라에서 평면으로(아래로)* 향함
    h = -d                                # 원점-평면 거리(양수)
    g = n                                 # 중력(아래) 방향 = 카메라에서 평면으로 향하는 단위 벡터
    # 광학 프레임에서 y 가 거의 아래이므로 g_y>0 이어야 정상(아니면 장면·ROI 이상)
    pitch = np.arctan2(g[2], g[1]); roll = np.arctan2(g[0], np.hypot(g[1], g[2]))
    return float(h), float(pitch), float(roll), g

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--npz'); ap.add_argument('--bag'); ap.add_argument('--frames', type=int, default=15)
    ap.add_argument('--roi', default='0.55,1.0,0.2,0.8', help='세로 시작,끝,가로 시작,끝(이미지 비율) — 기본: 아래쪽 45% 중앙 60%(바닥이 보이는 영역 가정)')
    ap.add_argument('--stride', type=int, default=4); ap.add_argument('--tol', type=float, default=0.01); ap.add_argument('--depth-scale', type=float, default=1.0, help='알려진 스케일 보정(측정 거리/Depth 거리)')
    a = ap.parse_args()
    if a.npz:
        z = np.load(a.npz); depth = z['depth'].astype(np.float64) * 0.001; K = z['K']
    else:
        depth, K = read_bag(a.bag, a.frames)
    depth = depth * a.depth_scale
    H, W = depth.shape; r = [float(x) for x in a.roi.split(',')]; roi = (int(r[0] * H), int(r[1] * H), int(r[2] * W), int(r[3] * W))
    P = depth_to_points(depth, K, roi, a.stride)
    if len(P) < 500: print(json.dumps({'error': f'유효 점 부족({len(P)}) — ROI/장면 확인'}, ensure_ascii=False)); sys.exit(2)
    n, d, inl = ransac_plane(P, tol=a.tol); h, p, r_, g = angles_from_plane(n, d)
    res = {'points_roi': int(len(P)), 'inliers': int(inl.sum()), 'inlier_ratio': round(float(inl.mean()), 3), 'rms_m': round(float(np.sqrt(np.mean((P[inl] @ n + d) ** 2))), 5),
           'camera_height_m': round(h, 4), 'pitch_rad_nose_down_positive': round(p, 4), 'pitch_deg': round(float(np.degrees(p)), 2), 'roll_rad': round(r_, 4), 'roll_deg': round(float(np.degrees(r_)), 2),
           'gravity_in_optical': [round(float(x), 4) for x in g], 'depth_scale_applied': a.depth_scale,
           'warning': None if g[1] > 0.5 else '중력 y 성분이 작음 — 평면이 바닥이 아닐 가능성(벽·물체)'}
    print(json.dumps(res, ensure_ascii=False, indent=1))

def read_bag(path, nframes):
    import rosbag2_py; from rclpy.serialization import deserialize_message; from sensor_msgs.msg import Image, CameraInfo
    rd = rosbag2_py.SequentialReader(); rd.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    imgs = []; K = None
    while rd.has_next() and (len(imgs) < nframes or K is None):
        t, data, _ = rd.read_next()
        if t == '/camera/depth/camera_info' and K is None: K = np.array(deserialize_message(data, CameraInfo).k).reshape(3, 3)
        elif t == '/camera/depth/image_raw' and len(imgs) < nframes:
            m = deserialize_message(data, Image); assert m.encoding == '16UC1', m.encoding
            imgs.append(np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width).astype(np.float64))
    if not imgs or K is None: raise SystemExit('bag 에 depth/camera_info 가 없음')
    st = np.stack(imgs); st[st == 0] = np.nan; return np.nanmedian(st, axis=0) * 0.001, K   # 0 = 무효 → 시간 중앙값(mm→m)
if __name__ == '__main__': main()
