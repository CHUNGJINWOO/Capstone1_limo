#!/usr/bin/env python3
"""기록의 한 시점 스캔을 저장 지도들에 전역 정합해 '초기 위치'를 찾는다(오프라인, 원본 읽기만).
사용(ROS setup 셸): initpose.py <bag 폴더> <시작초> <지도 폴더(map.yaml, map.pgm)> …
학습 메모
  * 정합기는 Agent 의 autoloc.Localizer 를 그대로 불러 쓴다(그 파일은 고치지 않는다). UNIQUE 가 아니면 초기 위치로 쓰지 않는다.
  * 좌표는 base_footprint. 참값이 아니라 '이 스캔과 가장 잘 맞는 자리'다.
"""
import json, sys
from pathlib import Path
import numpy as np
sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[3]
AG = ROOT / 'experiments/d31_final_integration_20261204_F1n0/app/fleet_control/agent/limo_robot_agent'
sys.path.insert(0, str(AG))
from limo_robot_agent.autoloc import Localizer
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
import yaml
from PIL import Image

def load_map(d):
    m = yaml.safe_load((Path(d) / 'map.yaml').read_text())
    px = np.array(Image.open(Path(d) / 'map.pgm'), dtype=np.float32)
    p = px / 255.0 if m.get('negate') else (255 - px) / 255.0
    return np.flipud(p > m['occupied_thresh']).copy(), np.flipud(p < m['free_thresh']).copy(), float(m['resolution']), list(m['origin'])

def scan_at(bag, t_rel, topic='/scan'):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    t0 = None; laser = None
    while r.has_next():
        t, d, ts = r.read_next()
        t0 = t0 or ts
        if t == '/tf_static':
            for tr in deserialize_message(d, TFMessage).transforms:
                if tr.child_frame_id in ('base_link', 'laser_link'):
                    laser = (laser or {}); laser[tr.child_frame_id] = (tr.transform.translation.x, tr.transform.translation.y)
        if t == topic and (ts - t0) * 1e-9 >= t_rel:
            bx = laser.get('base_link', (0, 0)); lx = laser['laser_link']
            return deserialize_message(d, LaserScan), (bx[0] + lx[0], bx[1] + lx[1], 0.0)
    raise SystemExit('스캔 없음')

if __name__ == '__main__':
    bag, t_rel = sys.argv[1], float(sys.argv[2])
    s, base_laser = scan_at(bag, t_rel)
    for d in sys.argv[3:]:
        loc = Localizer(*load_map(d), base_laser=base_laser)
        out = loc.locate(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
        b = out.get('best') or {}
        print(json.dumps(dict(map=d, t=t_rel, status=out['status'], reason=out['reason'], base_laser=base_laser,
              best={k: round(b[k], 3) for k in ('x', 'y', 'yaw', 'ratio', 'ray') if k in b}), ensure_ascii=False))
