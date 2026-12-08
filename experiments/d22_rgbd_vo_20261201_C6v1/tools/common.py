"""11-30 실차 정지 기록(색상 + 색상 정합 Depth) 읽기(읽기 전용)."""
import glob
import math
import sqlite3
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'vo'))
sys.path.insert(0, str(ROOT.parent / 'd20_terrain_trav_20261201_C6t1' / 'terrain'))
sys.path.insert(0, str(ROOT.parent / 'd20_terrain_trav_20261201_C6t1' / 'tools'))
import calibrate_bag as CB          # noqa: E402  (TF 사슬 계산 재사용, 읽기만)
import geometry as G                # noqa: E402

BAG = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/raw_results/limo_runs/20261130_field_192001/data/181450_f5depth/bag')
MAX_PAIR_S = 0.017                  # 색상-Depth 시각 차 허용(Depth 29 Hz의 반 주기)


def load():
    """[{t, gray, depth(m, NaN), dt_ms}], K, T_bc(TF), 기타."""
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage, Image, LaserScan
    depths, info, tf, _, _ = CB.read_bag(BAG, 4)
    db = glob.glob(str(BAG / '*.db3'))[0]
    c = sqlite3.connect('file:%s?mode=ro&immutable=1' % db, uri=True)
    t = dict((n, i) for i, n in c.execute('select id,name from topics'))

    def read(name, cls):
        for (data,) in c.execute('select data from messages where topic_id=? order by timestamp', (t[name],)):
            m = deserialize_message(data, cls)
            yield m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m

    dep = list(read('/camera/depth/image_raw', Image))
    ds = np.array([s for s, _ in dep])
    frames, skipped = [], 0
    for s, m in read('/camera/color/image_raw/compressed', CompressedImage):
        k = int(np.argmin(np.abs(ds - s)))
        if abs(ds[k] - s) > MAX_PAIR_S:
            skipped += 1
            continue
        gray = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_GRAYSCALE)
        im = dep[k][1]
        d = np.frombuffer(bytes(im.data), np.uint16).reshape(im.height, im.width).astype(np.float32) * 1e-3
        d[d <= 0] = np.nan
        frames.append({'t': s, 'gray': gray, 'depth': d, 'dt_ms': 1000 * (ds[k] - s)})
    scans = [(s, np.array(m.ranges, float), m.range_min, m.range_max) for s, m in read('/scan', LaserScan)]
    c.close()
    K = np.array([[info.k[0], 0, info.k[2]], [0, info.k[4], info.k[5]], [0, 0, 1.0]])
    T_bc = CB.chain(tf, depths[0].header.frame_id, 'base_footprint')
    return frames, K, T_bc, {'skipped_pairs': skipped, 'scans': scans}


def mount_from_floor(height=0.185, pitch_deg=1.08, roll_deg=-0.33, x=0.084, y=0.03):
    """바닥 맞춤(지형 연구 cli_r3_f5depth_1130)의 광학 축 장착값으로 만든 T_bc. 바닥이 base z=0이 되게 한다(합성 이동 전용 가정)."""
    T = np.eye(4)
    T[:3, :3] = G.optical_to_base(math.radians(pitch_deg), math.radians(roll_deg))
    T[:3, 3] = [x, y, height]
    return T
