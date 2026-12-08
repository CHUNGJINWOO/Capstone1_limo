#!/usr/bin/env python3
"""H107 실차 bag 에서 Raw Depth(16UC1)·CameraInfo·헤더를 추출해 npz 로 저장한다(읽기 전용, bag 불변).
사용: python3 -s extract_h107_frames.py <bag 디렉터리> <출력 npz> <라벨>
  - 코덱 비교·XYZ 비교의 *동일 입력*을 만들기 위한 단계. 각 프레임의 header.stamp(sec,nanosec)·frame_id·step·encoding 을 그대로 보존한다.
  - 시스템 numpy 1.x + cv2 가 필요하므로 `python3 -s`(사용자 site-packages 무시)로 실행한다."""
import hashlib, json, sys
from pathlib import Path
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, CameraInfo
bag, out, label = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
rd = rosbag2_py.SequentialReader(); rd.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
frames, stamps, recv, infos, meta = [], [], [], [], None
while rd.has_next():
    t, d, ts = rd.read_next()
    if t == '/camera/depth/image_raw':
        m = deserialize_message(d, Image)
        assert m.encoding == '16UC1' and not m.is_bigendian and m.step == m.width * 2, (m.encoding, m.step)
        frames.append(np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width).copy())
        stamps.append((m.header.stamp.sec, m.header.stamp.nanosec)); recv.append(ts)
        meta = dict(frame_id=m.header.frame_id, encoding=m.encoding, width=m.width, height=m.height, step=m.step)
    elif t == '/camera/depth/camera_info':
        c = deserialize_message(d, CameraInfo)
        infos.append(dict(stamp=(c.header.stamp.sec, c.header.stamp.nanosec), frame_id=c.header.frame_id, width=c.width, height=c.height,
                          K=list(c.k), D=list(c.d), R=list(c.r), P=list(c.p), distortion_model=c.distortion_model))
F = np.stack(frames); S = np.array(stamps, np.int64)
ci0 = infos[0]
same = all({k: v for k, v in i.items() if k != 'stamp'} == {k: v for k, v in ci0.items() if k != 'stamp'} for i in infos)
np.savez(out, depth=F, stamp=S, recv_ns=np.array(recv, np.int64))
json.dump(dict(label=label, bag=str(bag), bag_sha256=hashlib.sha256((bag / 'bag_0.db3').read_bytes()).hexdigest(), n_frames=len(F), image=meta,
               camera_info_count=len(infos), camera_info_static_fields_identical=same, camera_info=ci0,
               stamp_monotonic=bool((np.diff(S[:, 0] * 10**9 + S[:, 1]) > 0).all()),
               frame_period_ms_p50=float(np.median(np.diff(S[:, 0] * 10**9 + S[:, 1])) / 1e6),
               zero_pixel_ratio=float((F == 0).mean()), min_nonzero=int(F[F > 0].min()), max_value=int(F.max())),
          open(out.with_suffix('.json'), 'w'), ensure_ascii=False, indent=1)
print(label, F.shape, 'zero ratio', round(float((F == 0).mean()), 3), 'CameraInfo 동일', same)
