#!/usr/bin/env python3
"""XYZ 복원 비교: bag 의 *기록된* `/camera/depth/points`(Astra 드라이버 point_cloud_xyz 출력) vs *Raw Depth+CameraInfo 로 노트북에서 다시 계산한 XYZ*.
사용: python3 -s xyz_compare.py <bag 디렉터리> <라벨> <출력 json> [코덱(기본 zstd3: 압축 왕복 뒤 복원본으로 계산)]
공식(depth_image_proc/Astra 와 동일 가정): z=depth_mm*0.001, x=(u-cx')/fx'*z, y=(v-cy')/fy'*z (cx',fx' = CameraInfo.P 의 사영 행렬; K 와 같으면 동일), 무효(0)=NaN.
프레임 짝짓기: header.stamp 일치. 비교: NaN 위치 일치, 유효 점 최대·평균 절대 차이(m), float32 비트 일치 비율, 필드·frame_id·stamp 보존."""
import json, sys
import numpy as np, rosbag2_py
sys.path.insert(0, '/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126/capstone_ws/src/limo_depth_codec/scripts')
import depthcodec as dc
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
bag, label, out = sys.argv[1], sys.argv[2], sys.argv[3]; codec = sys.argv[4] if len(sys.argv) > 4 else 'zstd3'
rd = rosbag2_py.SequentialReader(); rd.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
depth, pts, ci = {}, {}, None
while rd.has_next():
    t, d, _ = rd.read_next()
    if t == '/camera/depth/image_raw': m = deserialize_message(d, Image); depth[(m.header.stamp.sec, m.header.stamp.nanosec)] = m
    elif t == '/camera/depth/points': m = deserialize_message(d, PointCloud2); pts[(m.header.stamp.sec, m.header.stamp.nanosec)] = m
    elif t == '/camera/depth/camera_info' and ci is None: ci = deserialize_message(d, CameraInfo)
K, P = np.array(ci.k).reshape(3, 3), np.array(ci.p).reshape(3, 4)
fx, fy, cx, cy = P[0, 0], P[1, 1], P[0, 2], P[1, 2]
common = sorted(set(depth) & set(pts)); res = dict(label=label, codec=codec, depth_msgs=len(depth), points_msgs=len(pts), matched_by_stamp=len(common),
    K_equals_P=bool(np.allclose(K[[0, 1, 0, 1], [0, 1, 2, 2]], [P[0, 0], P[1, 1], P[0, 2], P[1, 2]])), fx=fx, fy=fy, cx=cx, cy=cy)
m0 = pts[common[0]]; res['points_layout'] = dict(width=m0.width, height=m0.height, point_step=m0.point_step, row_step=m0.row_step, is_dense=m0.is_dense, fields=[(f.name, f.offset, f.datatype) for f in m0.fields], frame_id=m0.header.frame_id, depth_frame_id=depth[common[0]].header.frame_id, data_len=len(m0.data))
u, v = np.meshgrid(np.arange(640), np.arange(400)); nan_mismatch, maxd, meand, bit_eq, valid_cnt, hdr_ok, worst = 0, 0.0, [], [], [], 0, None
for k in common:
    im = depth[k]; di = dc.DepthImage('16UC1', im.width, im.height, im.step, im.is_bigendian, bytes(im.data))
    r = dc.decode(dc.encode(di, codec)); assert r.data == di.data
    px = np.frombuffer(r.data, '<u2').reshape(400, 640); z = px.astype(np.float32) * np.float32(0.001); z[px == 0] = np.nan
    x = ((u - cx) / fx * z).astype(np.float32); y = ((v - cy) / fy * z).astype(np.float32)
    p = pts[k]; a = np.frombuffer(bytes(p.data), np.uint8).reshape(p.height, p.width, p.point_step)
    rec = np.stack([a[..., 0:4].copy().view('<f4')[..., 0], a[..., 4:8].copy().view('<f4')[..., 0], a[..., 8:12].copy().view('<f4')[..., 0]], -1)
    mine = np.stack([x, y, z], -1)
    nan_r, nan_m = np.isnan(rec[..., 2]), np.isnan(mine[..., 2])
    nan_mismatch += int((nan_r != nan_m).sum()); both = ~nan_r & ~nan_m; valid_cnt.append(int(both.sum()))
    dd = np.abs(rec[both] - mine[both]); maxd = max(maxd, float(dd.max()) if dd.size else 0.0); meand.append(float(dd.mean()) if dd.size else 0.0)
    bit_eq.append(float((rec[both].view(np.uint32) == mine[both].view(np.uint32)).mean()))
    hdr_ok += int(p.header.stamp == im.header.stamp and p.header.frame_id == im.header.frame_id)
    if dd.size and dd.max() >= maxd: worst = dict(stamp=k, max_abs_diff_m=float(dd.max()), at_z_m=float(mine[both][np.unravel_index(dd.argmax(), dd.shape)[0]][2]))
res.update(nan_position_mismatch_total=nan_mismatch, valid_points_per_frame_mean=float(np.mean(valid_cnt)), max_abs_diff_m=maxd, mean_abs_diff_m=float(np.mean(meand)),
           float32_bit_equal_ratio_mean=float(np.mean(bit_eq)), header_stamp_frame_id_equal=f'{hdr_ok}/{len(common)}', worst=worst)
json.dump(res, open(out, 'w'), indent=1, ensure_ascii=False); print(json.dumps({k: res[k] for k in ('label', 'matched_by_stamp', 'nan_position_mismatch_total', 'max_abs_diff_m', 'mean_abs_diff_m', 'float32_bit_equal_ratio_mean', 'header_stamp_frame_id_equal')}, ensure_ascii=False))
