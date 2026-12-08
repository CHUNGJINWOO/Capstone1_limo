#!/usr/bin/env python3
"""record.sh 가 만든 bag 의 깊이에 기존 계단·낙차 판정(d7/cliff/cliff_profile.py)을 오프라인으로 적용한다. 기록 분석만 하며 속도·costmap 에 연결하지 않는다.

사용: cliff_offline.py <bag 폴더> <새 결과.jsonl> [--camera-z 0.192] [--camera-x 0.084] [--pitch 0.044] [--roll 0.002]

학습 메모
  * 카메라 자세는 시험 런치의 정적 TF 와 같은 장착값이다. 실측 보정 전이므로 먼저 '평평한 바닥' 기록에서 GROUND_OBSERVED 가 나오는지,
    calibration.suspect 가 없는지를 본다. 그렇지 않으면 낙차 결과를 해석하지 않는다.
  * GROUND_OBSERVED 는 주행 허가가 아니다. 가파른 계단·유리·낭떠러지는 GROUND_LOST_AHEAD(UNKNOWN)로 같게 보인다.
  * 장면이 0장이면 실패한다.
"""
import argparse
import collections
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'd7_c05_stall_restore_cliff_20261130_Q2v7' / 'cliff'))
sys.dont_write_bytecode = True
import cliff_profile as cp  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag'); ap.add_argument('out')
    ap.add_argument('--camera-z', type=float, default=0.192); ap.add_argument('--camera-x', type=float, default=0.084)
    ap.add_argument('--pitch', type=float, default=0.044); ap.add_argument('--roll', type=float, default=0.002)
    a = ap.parse_args()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    info, count, states = None, 0, collections.Counter()
    rotation = cp.rotation_from_pitch(a.pitch, a.roll)
    translation = np.array([a.camera_x, 0.0, a.camera_z])
    with open(a.out, 'x') as f:
        while reader.has_next():
            topic, data, _ = reader.read_next()
            if topic == '/rec/camera_info':
                info = deserialize_message(data, CameraInfo)
            elif topic == '/rec/depth/compressed' and info is not None:
                m = deserialize_message(data, CompressedImage)
                depth = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_UNCHANGED)
                if depth is None or depth.dtype != np.uint16 or depth.shape != (info.height, info.width):
                    states['BAD_FRAME'] += 1
                    continue
                cam = cp.Camera(info.k[0], info.k[4], info.k[2], info.k[5], rotation, translation)
                r = cp.observe(depth.astype(float) / 1000.0, cam)
                count += 1
                states['%s/%s' % (r['state'], r['classification'])] += 1
                if r['calibration'].get('suspect'):
                    states['CALIBRATION_SUSPECT'] += 1
                f.write(json.dumps(dict(r, stamp=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)) + '\n')
    if not count:
        raise SystemExit('FAIL 판정한 깊이 장면이 0장 %s' % dict(states))
    print(json.dumps({'frames': count, 'states': dict(states)}, ensure_ascii=False))


if __name__ == '__main__':
    main()
