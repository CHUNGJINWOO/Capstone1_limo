#!/usr/bin/env python3
"""[Claude-06] 기록 전용 tap의 호출 비용·장애 거동(ROS 노드 없음, d26 원본은 import만). 사용: python3 -s -B bench_tap.py <기록 결과를 둘 폴더>"""
import os, signal, socket, subprocess, sys, tempfile, time
from pathlib import Path
import numpy as np
C = Path(__file__).resolve().parents[2] / 'd26_wifi_clock_20261201_C3w1/candidate/edge_link'
sys.path.insert(0, str(C))
from unverified_tap import Tap, MAX_DATAGRAM
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage, LaserScan
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped

OUT = Path(sys.argv[1]); OUT.mkdir()
depth = bytes(serialize_message(CompressedImage(format='16UC1; ldc1 zstd3', data=bytes(55000))))
m = LaserScan(); m.ranges = [1.0] * 244; scan = bytes(serialize_message(m))
odom = bytes(serialize_message(Odometry()))
tfm = TFMessage(transforms=[TransformStamped() for _ in range(6)])
tf = bytes(serialize_message(tfm))
q = lambda a: 'p50 %.1f p99 %.1f 최대 %.0f µs' % (np.percentile(a, 50) * 1e6, np.percentile(a, 99) * 1e6, max(a) * 1e6)
a = []
for _ in range(5000):
    t = time.perf_counter(); bytes(serialize_message(tfm)); a.append(time.perf_counter() - t)
print('on_tf에 추가되는 serialize(TF 6개):', q(a))


def run(label, tap, seconds, rates, hold=None):
    """rates: [(topic, blob, Hz)]. 실제 주기로 보내며 send 호출 시간과 결과를 센다."""
    due = {t: 0.0 for t, _, _ in rates}; times = {t: [] for t, _, _ in rates}; n = {t: 0 for t, _, _ in rates}
    start = time.perf_counter()
    while time.perf_counter() - start < seconds:
        now = time.perf_counter() - start
        if hold: hold(now)
        for topic, blob, hz in rates:
            if now >= due[topic]:
                due[topic] += 1 / hz
                t = time.perf_counter(); tap.send(topic, blob, False, 'CLOCK_OFFSET_EXCEEDS_LIMIT'); times[topic].append(time.perf_counter() - t); n[topic] += 1
        time.sleep(0.0005)
    print('== %s: 보낸 시도 %s, 결과 %s' % (label, n, tap.counts))
    for topic in times:
        print('   %-26s %s' % (topic, q(times[topic])))
    return n


RATES = [('/camera/depth/ldc', depth, 27), ('/camera/depth/camera_info', odom, 27), ('/scan', scan, 10), ('/odom_nav2', odom, 20), ('/tf', tf, 60)]
run('끔', Tap(''), 2, RATES)
run('기록기 없음', Tap('/run/user/%d/uvt-none/s' % os.getuid()), 3, RATES)
d = tempfile.mkdtemp(prefix='uvt-', dir='/run/user/%d' % os.getuid())
r = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM); r.bind(d + '/s')
run('수신 정지(읽지 않음)', Tap(d + '/s'), 3, RATES); r.close()
for label, stall in (('정상 기록기', None), ('기록기 1 s 정지(SIGSTOP) 3회', True), ('폭주(Depth 300 Hz)', 'burst')):
    d = tempfile.mkdtemp(prefix='uvt-', dir='/run/user/%d' % os.getuid())
    bag = OUT / ('bag_%s' % ('ok' if stall is None else 'stop' if stall is True else 'burst'))
    p = subprocess.Popen([sys.executable, '-s', '-B', str(C / 'unverified_recorder.py'), d + '/s', str(bag)], stdout=subprocess.PIPE, text=True)
    while not os.path.exists(d + '/s'): time.sleep(0.02)
    time.sleep(0.5)
    state = {'s': False}
    def hold(now, st=state):
        want = stall is True and (2 < now < 3 or 5 < now < 6 or 8 < now < 9)
        if want != st['s']:
            p.send_signal(signal.SIGSTOP if want else signal.SIGCONT); st['s'] = want
    tap = Tap(d + '/s')
    rates = RATES if stall != 'burst' else [('/camera/depth/ldc', depth, 300), ('/tf', tf, 600)]
    n = run(label, tap, 10, rates, hold)
    time.sleep(0.5); p.send_signal(signal.SIGCONT); p.send_signal(signal.SIGINT); out = p.communicate(timeout=30)[0]
    print('   기록기: %s' % out.strip()[-400:]); print('   기록 폴더 파일:', sorted(x.name for x in bag.iterdir()))
# 경로 한도
long_path = '/run/user/%d/' % os.getuid() + 'x' * 120
t = Tap(long_path); t.send('/scan', scan, True, ''); print('== 108자 초과 경로: 예외 없음, 결과', t.counts)
p = subprocess.run([sys.executable, '-s', '-B', str(C / 'unverified_recorder.py'), long_path, str(OUT / 'bag_long')], capture_output=True, text=True, timeout=20)
print('   기록기 rc=%d %s' % (p.returncode, p.stderr.strip().splitlines()[-1] if p.stderr else ''), '| bag 폴더 생성됨:', (OUT / 'bag_long').exists())
# 소켓 폴더 소유 확인 여부(공유 폴더에 다른 수신자가 있어도 보냄)
d = tempfile.mkdtemp(prefix='uvt-', dir='/tmp'); os.chmod(d, 0o777)
r = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM); r.bind(d + '/s'); r.setblocking(False)
t = Tap(d + '/s'); t.send('/scan', scan, True, '')
print('== 모두 쓰기 가능한 폴더의 수신자에게도 보냄:', t.counts, '받은 바이트', len(r.recv(10000))); r.close()
