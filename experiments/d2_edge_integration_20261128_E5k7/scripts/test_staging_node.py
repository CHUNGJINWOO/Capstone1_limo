"""d2_central_staging_node 격리 시험: Mock Edge(domain 218, UDP XML) → [staging 노드] → 소비자(domain 219, D3 shm_local XML). 비특권 netns(lo 만)에서 실행(run_staging_test.sh).
**Mock Edge 입력이므로 '실제 D2 구현과 D3 런타임의 연결 검증'이 아니다.** 확인하는 것: ① 세션 JSON·세대 전환 ② backlog 폐기 ③ LDC 헤더·CameraInfo·TF 선별 ④ 원시 PointCloud 미통과
⑤ 두 참가자에 서로 다른 XML 이 실제로 적용되는지(UDP 소켓 포트 범위로 확인). 검증 수준: virtual_network 가 아니라 isolated_ros2(lo)."""
import json, os, struct, subprocess, sys, time, zlib
from pathlib import Path
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from limo_dist_msgs.msg import EdgeHeartbeat
HERE = Path(__file__).resolve().parent; D2 = HERE.parent; OUT = Path(os.environ['T_OUT']); NETD, LOCD = 218, 219
D3 = next(Path(os.environ['D3_DIR']).glob('fastdds_shm_local.xml'))
NETXML = str(D2 / 'config/fastdds_d2_combined_mtu1200.xml'); LOCXML = str(D3)
BE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT); REL = lambda d: QoSProfile(depth=d, reliability=ReliabilityPolicy.RELIABLE)
TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
def ctx(domain, xml):
    os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = xml; c = Context(); c.init(domain_id=domain); return c
R = []
def check(n, ok, d=''): R.append(bool(ok)); print(f"[{'PASS' if ok else 'FAIL'}] {n} {d}", flush=True)
def ldc(codec=6, w=640, h=400, raw=512000, payload=b'x' * 200):
    pre = struct.pack('<4sBBBBIIIIIII', b'LDC1', 1, codec, 0, 0, w, h, w * 2, raw, len(payload), 0, 0); return pre + struct.pack('<I', zlib.crc32(pre) & 0xffffffff) + payload
# 소비자(local domain, D3 XML) 먼저, 그 다음 Mock Edge(net domain, UDP XML). 어댑터는 별도 프로세스(자기 환경변수 전환).
cl = ctx(LOCD, LOCXML); nl = Node('t_consumer', context=cl); got = {k: [] for k in ('scan', 'odom', 'tf', 'tf_static', 'ldc', 'info', 'session')}
sess = []
for k, T, tp, q in (('scan', LaserScan, '/d3/edge/scan', BE), ('odom', Odometry, '/d3/edge/odom_nav2', REL(20)), ('tf', TFMessage, '/d3/edge/tf', REL(100)), ('tf_static', TFMessage, '/d3/edge/tf_static', TL),
                    ('ldc', CompressedImage, '/d3/edge/depth/ldc', REL(2)), ('info', CameraInfo, '/d3/edge/depth/camera_info', REL(2))):
    nl.create_subscription(T, tp, (lambda kk: lambda m: got[kk].append(m))(k), q)
nl.create_subscription(String, '/d3/edge/session', lambda m: sess.append(json.loads(m.data)), TL)
cn = ctx(NETD, NETXML); nn = Node('t_mock_edge', context=cn)
hbp = nn.create_publisher(EdgeHeartbeat, '/edge/heartbeat', BE); sp = nn.create_publisher(LaserScan, '/scan', BE); op = nn.create_publisher(Odometry, '/odom_nav2', REL(20))
lp = nn.create_publisher(CompressedImage, '/camera/depth/ldc', REL(2)); ip = nn.create_publisher(CameraInfo, '/camera/depth/camera_info', REL(2)); tp_ = nn.create_publisher(TFMessage, '/tf', REL(100))
pcp = nn.create_publisher(PointCloud2, '/camera/depth/points', BE)
ex = [SingleThreadedExecutor(context=cn), SingleThreadedExecutor(context=cl)]; ex[0].add_node(nn); ex[1].add_node(nl)
def spin(s):
    end = time.time() + s
    while time.time() < end:
        for e in ex: e.spin_once(timeout_sec=0.005)
# 어댑터 프로세스
adp = subprocess.Popen([sys.executable, '-s', str(HERE / 'd2_central_staging_node.py'), '--net-domain', str(NETD), '--net-xml', NETXML, '--local-domain', str(LOCD), '--local-xml', LOCXML, '--assume-synced',
                        '--status-file', str(OUT / 'adapter_status.json')], stdout=open(OUT / 'adapter.log', 'w'), stderr=subprocess.STDOUT)
state = {'boot': 111}
def now_stamp(m, dt=0.0):
    t = time.time() + dt; m.header.stamp.sec, m.header.stamp.nanosec = int(t), int((t % 1) * 1e9)
def beat():
    m = EdgeHeartbeat(); m.boot_id = state['boot']; m.state = 3; m.generation = 1; m.session_id = 5; hbp.publish(m)
def feed(n=10, info_k=476.0, stale=False, extra_tf=True):
    for _ in range(n):
        beat(); s = LaserScan(); s.header.frame_id = 'laser_link'; now_stamp(s, -50 if stale else 0); sp.publish(s)
        o = Odometry(); o.header.frame_id = 'odom'; o.child_frame_id = 'base_footprint'; now_stamp(o); op.publish(o)
        c = CompressedImage(); c.format = '16UC1; ldc1'; c.data = list(ldc()); now_stamp(c); lp.publish(c)
        i = CameraInfo(); i.header.frame_id = 'camera_depth_optical_frame'; i.width, i.height = 640, 400; i.k = [info_k, 0.0, 318.0, 0.0, info_k, 196.0, 0.0, 0.0, 1.0]; now_stamp(i); ip.publish(i)
        t = TransformStamped(); t.header.frame_id, t.child_frame_id = 'odom', 'base_footprint'; ts = [t]
        if extra_tf: t2 = TransformStamped(); t2.header.frame_id, t2.child_frame_id = 'map', 'odom'; ts.append(t2)
        tm = TFMessage(); tm.transforms = ts; tp_.publish(tm); pc = PointCloud2(); pc.header.frame_id = 'camera_depth_optical_frame'; pcp.publish(pc); spin(0.1)
try:
    spin(3.0)                                                          # 발견 대기
    feed(5); spin(1.5)                                                 # 첫 세대 backlog 보류 구간(1 s)
    got_before = {k: len(v) for k, v in got.items()}; feed(20); spin(0.5)
    n = {k: len(v) for k, v in got.items()}
    check('session_published_epoch1_connected', any(s['epoch'] == 1 and s['connected'] and s['boot_id'] == '111' for s in sess), str(sess[-1:] ))
    check('sensor_streams_forwarded_after_hold', n['scan'] > got_before['scan'] and n['odom'] > got_before['odom'] and n['ldc'] > got_before['ldc'] and n['info'] > got_before['info'], str(n))
    check('only_odom_base_tf_forwarded', n['tf'] > 0 and all((t.header.frame_id, t.child_frame_id) == ('odom', 'base_footprint') for m in got['tf'] for t in m.transforms), f"tf msgs={n['tf']}")
    # 원시 PointCloud 는 어댑터가 구독조차 하지 않는다 → local 에 /d3/edge/*points* 토픽이 없어야 함
    names = [nm for nm, _ in nl.get_topic_names_and_types()]; check('raw_pointcloud_not_staged', not any('point' in nm.lower() for nm in names if nm.startswith('/d3/')), str([x for x in names if x.startswith('/d3/')]))
    # 하트비트 공백 1.6 s → 새 세대
    e_before = sess[-1]['epoch']; spin(1.6); feed(15); spin(1.0)
    check('link_gap_new_epoch_and_disconnect_seen', sess[-1]['epoch'] == e_before + 1 and any(not s['connected'] for s in sess), f"epochs={[ (s['epoch'], s['connected']) for s in sess]}")
    # Edge 재부팅(boot_id 변경) → 또 새 세대
    state['boot'] = 222; feed(6); spin(0.5); check('boot_change_new_epoch', sess[-1]['boot_id'] == '222' and sess[-1]['epoch'] == e_before + 2, str(sess[-1]))
    # CameraInfo 변경 → 차단(connected=false)
    feed(15); feed(5, info_k=999.0); spin(1.0); st = json.load(open(OUT / 'adapter_status.json'))
    check('camera_info_change_blocks_session', st['block'] == 'CAMERA_INFO_CHANGED' and not sess[-1]['connected'], f"block={st['block']} last_session={sess[-1]}")
    check('motion_authority_none', st['motion_authority'] == 'NONE')
    # 프로파일 분리 확인: 어댑터 프로세스의 UDP 소켓 포트가 net 도메인 대역에만 있고 local 대역에는 없어야 한다(Fast DDS: 포트 = 7400 + 250*domain + ...)
    out = subprocess.run(['ss', '-uanpH'], capture_output=True, text=True).stdout.splitlines(); ports = sorted({int(l.split()[3].rsplit(':', 1)[1]) for l in out if f'pid={adp.pid},' in l})
    lo = lambda d: (7400 + 250 * d, 7400 + 250 * d + 249); inr = lambda p, d: lo(d)[0] <= p <= lo(d)[1]
    net_ports = [p for p in ports if inr(p, NETD)]; loc_ports = [p for p in ports if inr(p, LOCD)]
    check('net_participant_uses_udp', len(net_ports) > 0, f'udp ports in net domain band: {net_ports[:6]}')
    check('local_participant_no_udp_when_shm_profile', len(loc_ports) == 0, f'udp ports in local domain band: {loc_ports[:6]}  (비어 있지 않으면 local 참가자에 SHM 전용 XML 이 적용되지 않았다 → 두 프로세스 분리 필요)')
    json.dump({'udp_ports': ports, 'sess': sess, 'status': st}, open(OUT / 'staging_test_detail.json', 'w'), ensure_ascii=False, indent=1)
finally:
    adp.terminate(); 
    try: adp.wait(5)
    except Exception: adp.kill()
ok = all(R); print('STAGING_TEST', 'ALL_PASS' if ok else 'SOME_FAIL', sum(R), '/', len(R)); sys.exit(0 if ok else 1)
