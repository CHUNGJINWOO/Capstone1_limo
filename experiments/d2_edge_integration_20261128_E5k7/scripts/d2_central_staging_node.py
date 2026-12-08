"""D2 Central 수신 어댑터 노드 — Edge(Tailscale UDP 참가자)에서 받은 센서·상태를 d2_staging_guard 로 검증해 D3 의 /d3/edge/* staging(Central-local 참가자)에 쓴다.
새 Gateway 가 아니다: 토픽 이름 변환 + 세대·stamp·CameraInfo·LDC1 헤더 검사만 하는 *얇은 어댑터*이며, 판단은 전부 d2_staging_guard.py(단위 시험됨)에 있다.
두 개의 rclpy Context(= 두 DDS 참가자)를 쓴다:
  net   : 호스트 간 링크(기본 domain 220, UDP 전용 XML·Discovery Server 환경변수). Edge 의 원 토픽 이름을 구독한다.
  local : Central 내부(D3, 기본 domain 은 D3 설정 따름, 기본 XML 은 D3 의 shm_local 계열). /d3/edge/* 만 발행한다. 원시 PointCloud 는 이 노드를 지나가지 않는다(압축 Depth LDC1 만).
  ※ XML 프로파일은 프로세스 환경변수(FASTRTPS_DEFAULT_PROFILES_FILE)로 정해지므로 Context 를 만들기 *직전*에 바꿔 보았다.
    **시험 결과(results/staging_test_run01): 두 번째 XML 은 적용되지 않았다 — local 참가자에도 UDP 소켓이 열렸다(FAIL).** 따라서 이 노드는 '한 프로세스에서 net=UDP, local=SHM 전용'을
    보장하지 않는다. D3 의 'UDP fallback 없는 SHM-only' 요구를 충족하려면 (a) 두 프로세스 분리 + 로컬 인계 수단 또는 (b) D3 와 합의한 다른 방식이 필요하다 — 미결정(D5 전 결정 항목).
주행 권한: 이 노드는 명령·승인 토픽을 구독도 발행도 하지 않는다(상태 JSON 의 motion_authority 는 항상 NONE). 센서 수신 복구는 주행 권한 복구가 아니다.
시계: 원본 header.stamp 를 고치지 않는다. 두 호스트 시계 근거(--clock-offset-ns)가 없으면 session.connected=false 로 D3 가 닫히게 한다(--assume-synced 는 같은 호스트 시험 전용)."""
import argparse, json, os, sys, time
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from limo_dist_msgs.msg import EdgeHeartbeat
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from d2_staging_guard import Config, StagingGuard
BE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT); REL = lambda d: QoSProfile(depth=d, reliability=ReliabilityPolicy.RELIABLE)
TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ns = lambda st: st.sec * 10**9 + st.nanosec

def make_ctx(domain, xml):
    if xml: os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = xml
    else: os.environ.pop('FASTRTPS_DEFAULT_PROFILES_FILE', None)
    c = Context(); c.init(domain_id=domain); return c

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--net-domain', type=int, default=220); ap.add_argument('--net-xml', default=''); ap.add_argument('--local-domain', type=int, default=221); ap.add_argument('--local-xml', default='')
    ap.add_argument('--assume-synced', action='store_true'); ap.add_argument('--clock-offset-ns', type=int, default=None); ap.add_argument('--status-file', default='')
    a = ap.parse_args()
    g = StagingGuard(Config(assume_synced=a.assume_synced)); g.clock_offset_ns = a.clock_offset_ns
    cn, cl = make_ctx(a.net_domain, a.net_xml), make_ctx(a.local_domain, a.local_xml)
    nn, nl = Node('d2_staging_net', context=cn), Node('d2_staging_local', context=cl)
    P = {'scan': nl.create_publisher(LaserScan, '/d3/edge/scan', BE), 'odom': nl.create_publisher(Odometry, '/d3/edge/odom_nav2', REL(20)), 'tf': nl.create_publisher(TFMessage, '/d3/edge/tf', REL(100)),
         'tf_static': nl.create_publisher(TFMessage, '/d3/edge/tf_static', TL), 'ldc': nl.create_publisher(CompressedImage, '/d3/edge/depth/ldc', REL(2)),
         'info': nl.create_publisher(CameraInfo, '/d3/edge/depth/camera_info', REL(2)), 'imu': nl.create_publisher(Imu, '/d3/edge/imu', BE),
         'session': nl.create_publisher(String, '/d3/edge/session', TL), 'status': nl.create_publisher(String, '/d3/edge/adapter_status', REL(1))}
    last_session = [None]
    def now_ns(): return time.time_ns() + (a.clock_offset_ns or 0)       # since_ns 는 Edge 시계 기준으로 표현
    def hb(m):
        g.on_heartbeat(time.monotonic(), now_ns(), getattr(m, 'boot_id', None), m.state)
    nn.create_subscription(EdgeHeartbeat, '/edge/heartbeat', hb, BE)
    def fwd(key, stream, T, topic, qos, stamp=lambda m: ns(m.header.stamp)):
        def cb(m):
            why = g.accept(stream, time.monotonic(), stamp(m))
            if why is None: P[key].publish(m)
        nn.create_subscription(T, topic, cb, qos)
    fwd('scan', 'scan', LaserScan, '/scan', BE); fwd('odom', 'odom', Odometry, '/odom_nav2', REL(20)); fwd('imu', 'imu', Imu, '/imu', BE)
    def on_ldc(m):
        why = g.check_ldc_header(bytes(m.data)) or g.accept('depth', time.monotonic(), ns(m.header.stamp))
        if why is None: P['ldc'].publish(m)
    nn.create_subscription(CompressedImage, '/camera/depth/ldc', on_ldc, REL(2))
    def on_info(m):
        fp = (m.header.frame_id, m.width, m.height, tuple(m.d), tuple(m.k), tuple(m.r), tuple(m.p), (m.roi.x_offset, m.roi.y_offset, m.roi.height, m.roi.width, m.roi.do_rectify), (m.binning_x, m.binning_y))
        if g.check_camera_info(fp) is None and g.accept('camera_info', time.monotonic(), ns(m.header.stamp)) is None: P['info'].publish(m)
    nn.create_subscription(CameraInfo, '/camera/depth/camera_info', on_info, REL(2))
    def on_tf(m, static):
        keep = [t for t in m.transforms if g.tf_allowed(t.header.frame_id, t.child_frame_id, static)]
        if keep and (static or g.connected): m.transforms = keep; P['tf_static' if static else 'tf'].publish(m)
    nn.create_subscription(TFMessage, '/tf', lambda m: on_tf(m, False), REL(100)); nn.create_subscription(TFMessage, '/tf_static', lambda m: on_tf(m, True), TL)
    def tick():
        g.heartbeat_lost(time.monotonic()); j = g.session_json()
        if j is not None and j != last_session[0]: P['session'].publish(String(data=json.dumps(j))); last_session[0] = j
        st = json.dumps(g.status()); P['status'].publish(String(data=st))
        if a.status_file: open(a.status_file, 'w').write(st)
    nl.create_timer(0.25, tick)
    ex = [SingleThreadedExecutor(context=cn), SingleThreadedExecutor(context=cl)]; ex[0].add_node(nn); ex[1].add_node(nl)
    import threading; threading.Thread(target=ex[0].spin, daemon=True).start()
    try: ex[1].spin()
    except KeyboardInterrupt: pass

if __name__ == '__main__': main()
