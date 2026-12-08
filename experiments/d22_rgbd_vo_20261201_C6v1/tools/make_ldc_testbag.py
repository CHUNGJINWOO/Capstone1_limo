#!/usr/bin/env python3
"""도구 시험용: 11-30 정지 기록의 앞부분을 원본 Depth 대신 ldc(zstd3) 압축본으로 바꾼 새 bag을 만든다(원본은 읽기만).
사용(ROS source 뒤): python3 -s -B tools/make_ldc_testbag.py <원본 bag> <새 폴더> <초>"""
import glob, sqlite3, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'vendor'))
import depthcodec as D
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CompressedImage, Image
src, dst, secs = sys.argv[1], sys.argv[2], float(sys.argv[3])
if Path(dst).exists():
    sys.exit('이미 있음: ' + dst)
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=dst, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
c = sqlite3.connect('file:%s?mode=ro&immutable=1' % glob.glob(src + '/*.db3')[0], uri=True)
topics = {i: (n, t, q) for i, n, t, q in c.execute('select id,name,type,offered_qos_profiles from topics')}
made = set()
t0 = c.execute('select min(timestamp) from messages').fetchone()[0]
for tid, ts, data in c.execute('select topic_id,timestamp,data from messages where timestamp<=? order by timestamp', (t0 + int(secs * 1e9),)):
    name, typ, qos = topics[tid]
    if name == '/camera/depth/image_raw':
        m = deserialize_message(data, Image)
        out = CompressedImage(); out.header = m.header; out.format = m.encoding + '; ldc1 zstd3'
        out.data = D.encode(D.DepthImage(m.encoding, m.width, m.height, m.step, m.is_bigendian, bytes(m.data)), 'zstd3')
        name, typ, data = '/camera/depth/ldc', 'sensor_msgs/msg/CompressedImage', serialize_message(out)
    if name not in made:
        w.create_topic(rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr', offered_qos_profiles=qos)); made.add(name)
    w.write(name, data, ts)
del w
print('written', dst, sorted(made))
