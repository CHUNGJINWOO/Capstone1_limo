"""[격리, ROS 노드 없음] 합성 평바닥·낙차 깊이를 record.sh 형식 bag 으로 써서 cliff_offline.py 를 돌린다."""
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import rosbag2_py
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage

H = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(H.parent / 'd7_c05_stall_restore_cliff_20261130_Q2v7' / 'cliff'))
sys.dont_write_bytecode = True
import cliff_profile as cp  # noqa: E402

out = Path(sys.argv[1]); out.mkdir(parents=True)
K = [455.0, 0.0, 320.0, 0.0, 455.0, 200.0, 0.0, 0.0, 1.0]
cam = cp.Camera(455.0, 455.0, 320.0, 200.0, cp.rotation_from_pitch(0.044, 0.002), np.array([0.084, 0.0, 0.192]))
full = cp.expected_floor(cam, (400, 640), cp.Params(stride=1, far_clip=6.0))
d, t, hit, point = full
rays_z = d[..., 2]


def floor_depth(drop_from=None):
    s = np.where(rays_z < -1e-9, -t[2] / rays_z, 0.0)
    if drop_from is not None:
        x = t[0] + s * d[..., 0]
        low = np.where(rays_z < -1e-9, (-0.3 - t[2]) / rays_z, 0.0)     # 그 앞은 0.3 m 아래 바닥
        s = np.where(x > drop_from, low, s)
    s[(s < 0) | (s > 6)] = 0
    return (s * 1000).astype(np.uint16)


results = {}
for name, depth in (('flat', floor_depth()), ('drop', floor_depth(0.55))):
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(out / name), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    for topic, kind in (('/rec/camera_info', 'sensor_msgs/msg/CameraInfo'), ('/rec/depth/compressed', 'sensor_msgs/msg/CompressedImage')):
        w.create_topic(rosbag2_py.TopicMetadata(name=topic, type=kind, serialization_format='cdr'))
    w.write('/rec/camera_info', serialize_message(CameraInfo(height=400, width=640, k=K)), 1)
    for i in range(3):
        m = CompressedImage(format='16UC1; png', data=cv2.imencode('.png', depth)[1].tobytes()); m.header.stamp.sec = i + 1
        w.write('/rec/depth/compressed', serialize_message(m), i + 2)
    del w
    p = subprocess.run([sys.executable, '-s', '-B', str(H / 'tools/cliff_offline.py'), str(out / name), str(out / (name + '.jsonl'))], capture_output=True, text=True)
    print(name, p.returncode, p.stdout.strip(), p.stderr.strip()[-300:])
    results[name] = json.loads(p.stdout)['states'] if p.returncode == 0 else {}
ok = results['flat'].get('GROUND_OBSERVED/FLOOR', 0) == 3 and any(k.startswith('CLIFF_CANDIDATE') and v == 3 for k, v in results['drop'].items())
print('ALL_PASS' if ok else 'FAILED %s' % results)
sys.exit(0 if ok else 1)
