"""Sim Link Bridge — Edge(LIMO 역할, 기본 domain 191)와 Central(노트북 역할, 기본 domain 192)을 잇는 allowlist 브리지.

무엇: 서로 다른 ROS_DOMAIN_ID의 두 그래프 사이에서 **허용 목록에 있는 항목만** 전달하고, 시험을 위해 단절·지연·보류(hold)·손실을
      주입할 수 있다. 같은 프로세스가 두 개의 rclpy Context(도메인)를 연다.
왜: 실제 구성에서는 이 자리에 claude-01의 limo_link(Zenoh) 또는 zenoh-bridge-ros2dds가 온다(PHASE1_DESIGN §5.3). 시뮬레이션에서는
    그 경계 하나만 이 파일로 대체하면 되므로 Edge·Central·웹 코드는 바뀌지 않는다("연결 경계"). 이 파일은 **Mock**이다.
허용 목록(코드에 고정, 설정으로 늘릴 수 없는 부분):
    Central→Edge : /edge/cmd_envelope(CmdEnvelope), 서비스 /edge/open_session, /edge/approve_drive(ApproveDrive), /edge/revoke_drive(Trigger)
                   (2026-11-26 Edge 계약 갱신으로 승인·철회 서비스 추가 — 승인 발급자 인증은 이 Mock이 하지 않는다)
    Edge→Central : /edge/heartbeat(EdgeHeartbeat), /edge/status_json(String)
    (추가 egress 센서 토픽은 --egress 로만, 반드시 Edge→Central 방향. 모터 입력 토픽 /cmd_vel* 는 거부한다)
    /edge/reset_latch 는 로컬 운영자용이라 **전달하지 않는다**(Central이 Edge 래치를 풀 수 없다).
장애 주입 제어: Unix 소켓(--ctl)에 JSON 한 줄 {"cut":bool,"hold":bool,"flush":true,"delay_ms":n,"loss":0..1}. 응답은 현재 카운터 JSON.
    ROS 토픽이 아니므로 Central/웹 쪽 노드가 우회 경로로 쓸 수 없다. 시험 전용이며 로컬 소켓 권한(0600)으로 보호한다.
한계: 단일 프로세스 파이썬이라 고대역 센서(Depth/RGB)에는 쓰지 않는다. 실제 네트워크 지연·재전송 특성은 흉내내지 않는다.
"""
import argparse, heapq, json, os, random, socket, threading, time
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String
from limo_dist_msgs.msg import CmdEnvelope, EdgeHeartbeat
from limo_dist_msgs.srv import ApproveDrive, OpenSession
from std_srvs.srv import Trigger

FORBIDDEN = ("/cmd_vel", "/cmd_vel_raw", "/cmd_vel_locked", "/limo_driver/cmd_vel", "/fleet/nav_cmd_vel", "/fleet/cmd_vel")
BE = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
RL = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
# egress QoS 등급(2026-11-26, Central SLAM/Nav2 연결용). Edge 쪽 구독은 BEST_EFFORT(어떤 발행자와도 호환)로 받고,
# Central 쪽 발행 QoS를 소비자 요구에 맞춘다: tf2 리스너는 RELIABLE(/tf)·TRANSIENT_LOCAL(/tf_static)을 요구하므로 BE로 내보내면 연결되지 않는다.
EGRESS_QOS = {
    "sensor": (BE, QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)),
    "reliable": (QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT), QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)),
    "static": (QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL),
               QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
}


class Link:
    """방향별 장애 상태와 전달 큐. fn은 '실제로 상대 도메인에 발행하는 함수'다."""
    def __init__(self):
        self.cut = self.hold = False
        self.delay_ms, self.loss = 0, 0.0
        self.held, self.heap, self.n = [], [], 0
        self.cnt = {"c2e": 0, "e2c": 0, "dropped": 0, "held": 0, "delayed": 0, "svc_forwarded": 0, "svc_failed": 0}
        self.lock = threading.Lock()
        self.rng = random.Random(7)

    def push(self, direction, fn):
        with self.lock:
            if self.cut or (self.loss and self.rng.random() < self.loss):
                self.cnt["dropped"] += 1; return
            if self.hold and direction == "c2e":      # 네트워크 안에 "갇힌" 명령 — 풀리면 한꺼번에 도착(오래된 명령 시험)
                self.held.append(fn); self.cnt["held"] += 1; return
            if self.delay_ms:
                self.n += 1; self.cnt["delayed"] += 1
                heapq.heappush(self.heap, (time.monotonic() + self.delay_ms / 1000.0, self.n, direction, fn)); return
        self._go(direction, fn)

    def _go(self, direction, fn):
        self.cnt[direction] += 1; fn()

    def pump(self):
        while True:
            time.sleep(0.005)
            due = []
            with self.lock:
                while self.heap and self.heap[0][0] <= time.monotonic():
                    due.append(heapq.heappop(self.heap)[2:])
            for d, fn in due: self._go(d, fn)

    def control(self, req):
        flush = []
        with self.lock:
            for k in ("cut", "hold", "delay_ms", "loss"):
                if k in req: setattr(self, k, req[k])
            if req.get("flush"): flush, self.held = self.held, []
        for fn in flush: self._go("c2e", fn)
        return dict(self.cnt, cut=self.cut, hold=self.hold, delay_ms=self.delay_ms, loss=self.loss, held_now=len(self.held))


def serve_ctl(path, link):
    if os.path.exists(path): os.unlink(path)
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM); s.bind(path); os.chmod(path, 0o600); s.listen(4)
    while True:
        c, _ = s.accept()
        try:
            line = c.makefile().readline()
            c.sendall((json.dumps(link.control(json.loads(line) if line.strip() else {})) + "\n").encode())
        except Exception as e:  # 제어 오류가 브리지를 죽이지 않게
            c.sendall((json.dumps({"error": str(e)}) + "\n").encode())
        finally: c.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--edge-domain", type=int, default=191); ap.add_argument("--central-domain", type=int, default=192)
    ap.add_argument("--ctl", required=True, help="장애 주입 Unix 소켓 경로")
    ap.add_argument("--egress", action="append", default=[],
                    help="/topic:pkg/msg/Type[:sensor|reliable|static] — Edge→Central 전달 추가(기본 sensor). 예: /tf_static:tf2_msgs/msg/TFMessage:static")
    a = ap.parse_args()
    ce, cc = Context(), Context(); ce.init(domain_id=a.edge_domain); cc.init(domain_id=a.central_domain)
    ne, nc = Node("sim_link_edge_side", context=ce), Node("sim_link_central_side", context=cc)
    link = Link()
    pub_e_cmd = ne.create_publisher(CmdEnvelope, "/edge/cmd_envelope", BE)
    nc.create_subscription(CmdEnvelope, "/edge/cmd_envelope", lambda m: link.push("c2e", lambda: pub_e_cmd.publish(m)), BE)
    pub_c_hb = nc.create_publisher(EdgeHeartbeat, "/edge/heartbeat", BE)
    ne.create_subscription(EdgeHeartbeat, "/edge/heartbeat", lambda m: link.push("e2c", lambda: pub_c_hb.publish(m)), BE)
    pub_c_st = nc.create_publisher(String, "/edge/status_json", RL)
    ne.create_subscription(String, "/edge/status_json", lambda m: link.push("e2c", lambda: pub_c_st.publish(m)), RL)
    for spec in a.egress:
        parts = spec.split(":")
        topic, typ, cls = parts[0], parts[1], (parts[2] if len(parts) > 2 else "sensor")
        if topic.startswith(FORBIDDEN): raise SystemExit(f"egress 거부(모터 경로): {topic}")
        sub_q, pub_q = EGRESS_QOS[cls]
        T = get_message(typ); p = nc.create_publisher(T, topic, pub_q)
        ne.create_subscription(T, topic, (lambda pp: lambda m: link.push("e2c", lambda: pp.publish(m)))(p), sub_q)
    def forward_service(srv_type, name, fail):
        """Central의 서비스 호출을 Edge 도메인으로 중계. 단절·실패 시 fail(res, 사유)로 '거부' 응답(성공으로 가장하지 않는다)."""
        cli = ne.create_client(srv_type, name)
        def handler(req, res):
            if link.cut:
                link.cnt["svc_failed"] += 1; return fail(res, "LINK_CUT")
            if not cli.wait_for_service(timeout_sec=1.0):
                link.cnt["svc_failed"] += 1; return fail(res, "EDGE_SERVICE_UNAVAILABLE")
            ev, box = threading.Event(), []
            f = cli.call_async(req); f.add_done_callback(lambda ff: (box.append(ff.result()), ev.set()))
            if not ev.wait(2.0) or not box or box[0] is None:
                link.cnt["svc_failed"] += 1; return fail(res, "EDGE_SERVICE_TIMEOUT")
            link.cnt["svc_forwarded"] += 1; return box[0]
        nc.create_service(srv_type, name, handler)
    def fail_accept(res, why): res.accepted, res.reason = False, why; return res
    def fail_trigger(res, why): res.success, res.message = False, why; return res
    forward_service(OpenSession, "/edge/open_session", fail_accept)
    forward_service(ApproveDrive, "/edge/approve_drive", fail_accept)
    forward_service(Trigger, "/edge/revoke_drive", fail_trigger)
    threading.Thread(target=link.pump, daemon=True).start()
    threading.Thread(target=serve_ctl, args=(a.ctl, link), daemon=True).start()
    exs = [SingleThreadedExecutor(context=ce), SingleThreadedExecutor(context=cc)]
    exs[0].add_node(ne); exs[1].add_node(nc)
    threading.Thread(target=exs[0].spin, daemon=True).start()
    print(f"sim_link_bridge ready edge={a.edge_domain} central={a.central_domain} ctl={a.ctl}", flush=True)
    try: exs[1].spin()
    except KeyboardInterrupt: pass
    finally:
        for c in (ce, cc):
            try: c.try_shutdown()
            except Exception: pass


if __name__ == "__main__":
    main()
