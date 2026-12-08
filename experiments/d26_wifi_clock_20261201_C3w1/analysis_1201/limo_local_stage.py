"""LIMO 안에서 기록한 bag(record_limo.sh)의 수신 시각 - header stamp: 센서→로컬 DDS까지의 지연(ROS 시계 같은 장치, 무선 없음).
ldc는 같은 stamp의 image_raw와 짝지어 압축·직렬화 추가 시간을 낸다. 읽기 전용."""
import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
for path in sys.argv[1:]:
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    ty = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [n for n in ('/camera/depth/image_raw', '/camera/depth/ldc', '/scan', '/odom_nav2') if n in ty]
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    got = {n: {} for n in want}
    while r.has_next():
        n, d, ts = r.read_next(); m = deserialize_message(d, get_message(ty[n]))
        got[n][m.header.stamp.sec * 10**9 + m.header.stamp.nanosec] = (ts, len(d))
    out = [path.split('/')[-3]]
    for n, v in got.items():
        if len(v) < 5: continue
        a = np.array([(ts - s) / 1e6 for s, (ts, _) in v.items()]); sz = np.median([b for _, b in v.values()])
        out.append('%s n=%d age p50 %.1f p90 %.1f p99 %.1f ms (%.0f KB)' % (n.split('/')[-1], len(a), *np.percentile(a, [50, 90, 99]), sz / 1024))
    if '/camera/depth/ldc' in got and '/camera/depth/image_raw' in got:
        c = np.array([(got['/camera/depth/ldc'][s][0] - got['/camera/depth/image_raw'][s][0]) / 1e6 for s in got['/camera/depth/ldc'] if s in got['/camera/depth/image_raw']])
        if len(c): out.append('ldc-raw(압축 추가) paired %d p50 %.1f p90 %.1f p99 %.1f ms' % (len(c), *np.percentile(c, [50, 90, 99])))
    print('\n  '.join(out))
