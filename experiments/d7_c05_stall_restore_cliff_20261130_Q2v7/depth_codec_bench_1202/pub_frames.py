"""[Claude-05] 실차 Depth 프레임을 29 Hz로 정해진 시간 발행(격리 netns 전용). kind=raw: sensor_msgs/Image 512 KB, kind=ldc: CompressedImage에 같은 크기의 압축본."""
import glob, struct, sys, time, zlib
import rclpy
from sensor_msgs.msg import Image, CompressedImage
kind, folder, seconds = sys.argv[1], sys.argv[2], float(sys.argv[3])
frames = []
for f in sorted(glob.glob(folder + '/floor_*.bin')):
    b = open(f, 'rb').read(); w, h, step = struct.unpack('<3I', b[:12]); frames.append((w, h, step, b[12:]))
rclpy.init(); n = rclpy.create_node('bench_pub')
if kind == 'raw':
    msgs = []
    for w, h, step, data in frames:
        m = Image(width=w, height=h, step=step, encoding='16UC1'); m.data = data; msgs.append(m)
    pub = n.create_publisher(Image, '/bench/depth', 10)
else:                                    # 압축 크기(약 60 KB)의 payload: 크기만 같으면 기록 비용에는 충분하다
    msgs = []
    for w, h, step, data in frames:
        m = CompressedImage(format='ldc-size-proxy'); m.data = (zlib.compress(data, 1) + bytes(60000))[:60000]; msgs.append(m)
    pub = n.create_publisher(CompressedImage, '/bench/depth', 10)
t0 = time.monotonic()
while pub.get_subscription_count() == 0 and time.monotonic() - t0 < 15: rclpy.spin_once(n, timeout_sec=0.1)
start = time.monotonic(); k = 0
while time.monotonic() - start < seconds:
    pub.publish(msgs[k % len(msgs)]); k += 1
    d = start + k / 29.0 - time.monotonic()
    if d > 0: time.sleep(d)
time.sleep(1.0)
print('PUBLISHED %d in %.1f s' % (k, seconds), flush=True)
rclpy.shutdown()
