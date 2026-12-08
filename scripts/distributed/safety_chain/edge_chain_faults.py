"""전체 안전 체인 장애 주입: Edge Command Gate → Motion Watchdog → Safety Gate → (mock) 드라이버 입력.

왜: Edge Gate 단독 시험은 "Gate가 0을 낸다/출력이 끊긴다"까지만 보여 준다. 실제로 모터 입력(/limo_driver/cmd_vel)에
비영(非0) 명령이 언제 멈추는지는 뒤 계층(기존 Watchdog·Safety Gate)과 함께 돌려야 알 수 있다.

재사용(수정 없음): fleet_control/tests/real_launch_chain_faults_20261123.py
  - 실제 real 런치 파일을 import해 Watchdog·Safety Gate 노드와 드라이버 remap만 실행하고, 가짜 Agent·가짜 센서·mock 드라이버를 붙인다.
  - 이 장치는 원래 `/fleet/nav_cmd_vel`에 직접 발행하므로, 여기서는 그 발행자를 없애고 Edge Gate를 Watchdog가 허용하는
    writer 이름(`velocity_smoother`)으로 실행한다 → 통합 시 Watchdog allow-list에 Edge Gate를 넣어야 함(설계 메모).
장애 (각각 스택을 새로 띄움)
  F1 Edge Gate SIGKILL (Central은 계속 명령)      F2 Central 명령 중단(링크·노트북 장애 모사)
  F3 Motion Watchdog SIGKILL                     F4 Safety Gate SIGKILL
판정: 장애 시각 t_f 이후 드라이버 입력에 비영 명령이 마지막으로 도착한 시각(지연), 그 뒤 비영 명령 없음.
한계: mock 드라이버 기준. 실제 limo_base·STM32 타임아웃·모터 제동은 시험하지 않는다(F4는 특히 하드웨어 의존).
실행: run_edge_chain_faults.sh (비특권 netns loopback, 격리 도메인)
"""
import importlib.util
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]  # scripts/distributed/safety_chain → 저장소 루트
RIG = ROOT / "fleet_control/tests/real_launch_chain_faults_20261123.py"
spec = importlib.util.spec_from_file_location("rig", RIG)
rig = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rig)
GATE_BIN = ROOT / "capstone_ws/install/dist/limo_dist_edge/lib/limo_dist_edge/edge_command_gate"
REAL = ROOT / "capstone_ws/src/limo_capstone/launch/limo_integrated_auto_mapping_real.launch.py"
SELF = Path(__file__).resolve()


def launch_child(unlocked):
    """기존 장치의 launch_child는 '첫 GroupAction에 드라이버 remap 2개'를 가정했는데, 현재 런치(e1f8f303)는 USB Resolver 도입으로
    구조가 바뀌어 그 가정이 깨졌다(장치 자체의 assert 실패로 확인). 장치 파일은 고치지 않고 여기서 같은 일을 한다:
    런치 파일이 정의한 드라이버 입력 토픽 상수(DRIVER_CMD_TOPIC)로 remap을 만들고, Watchdog·Safety Gate 노드는 런치 파일의
    최상위 Node 정의를 그대로(파라미터 포함) 쓴다."""
    import tempfile
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory as real
    from launch import LaunchDescription, LaunchService
    from launch.actions import GroupAction, SetLaunchConfiguration
    from launch_ros.actions import Node, SetRemap
    tmp = tempfile.mkdtemp()

    def fake(n):
        try:
            return real(n)
        except PackageNotFoundError:
            d = os.path.join(tmp, n); os.makedirs(os.path.join(d, "launch"), exist_ok=True); return d
    sp = importlib.util.spec_from_file_location("real_launch", REAL); mod = importlib.util.module_from_spec(sp)
    sp.loader.exec_module(mod); mod.get_package_share_directory = fake
    ld = mod.generate_launch_description()
    drv = mod.DRIVER_CMD_TOPIC
    wd = [n for n in ld.entities if isinstance(n, Node) and n.node_executable == "motion_watchdog"]
    gate = [n for n in ld.entities if isinstance(n, Node) and n.node_executable == "stall_detector_node"]
    assert len(wd) == 1 and len(gate) == 1, (len(wd), len(gate))
    driver = GroupAction(actions=[SetRemap(src="cmd_vel", dst=drv), SetRemap(src="/cmd_vel", dst=drv),
                                  Node(package=None, executable=str(RIG), name="mock_limo_base", arguments=["--mock-driver"], output="log")])
    cfg = [SetLaunchConfiguration("allow_motor_drive", "true" if unlocked else "false"), SetLaunchConfiguration("use_depth_camera", "false"),
           SetLaunchConfiguration("use_sim_time", "false")]
    svc = LaunchService(); svc.include_launch_description(LaunchDescription(
        [a for a in ld.entities if type(a).__name__ == "DeclareLaunchArgument"] + cfg + [driver, wd[0], gate[0]]))
    sys.exit(svc.run())


class Stack(rig.Stack):
    """장치의 Stack과 같지만 이 파일의 launch_child를 띄운다(프로세스 그룹 단위 종료·pid 조회는 그대로 재사용)."""
    def __init__(self, unlocked=True):
        rig.STACKS.append(self)
        self.p = subprocess.Popen([sys.executable, str(SELF), "--launch", "unlocked" if unlocked else "locked"],
                                  env=dict(os.environ, HOME=rig.HOME), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                  start_new_session=True)


class MovingEnv(rig.Env):
    """장치의 가짜 센서는 정지한 odometry만 낸다 → 실제 Safety Gate의 스톨 감지(명령은 있는데 움직임 없음)가 곧바로 전달을 막아,
    "장애 뒤 멈춤" 판정이 장애와 무관하게 통과해 버린다(첫 실행에서 주행 중 비영 명령이 2~3개뿐이라 발견).
    그래서 드라이버 입력에 마지막으로 도착한 (vx, wz)를 적분해 pose·twist가 움직이는 odometry를 낸다(단순 차동 기구학)."""
    def __init__(self, tag):
        self._pose = [0.0, 0.0, 0.0]
        self._last_t = None
        super().__init__(tag)

    def sensors(self):
        import math
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        now = time.monotonic()
        with self.lock:
            cmd = self.rows[-1] if self.rows and now - self.rows[-1][0] < 0.3 else (now, 0.0, 0.0)
        dt = 0.0 if self._last_t is None else now - self._last_t
        self._last_t = now
        x, y, th = self._pose
        x += cmd[1] * math.cos(th) * dt; y += cmd[1] * math.sin(th) * dt; th += cmd[2] * dt
        self._pose = [x, y, th]
        st = self.n.get_clock().now().to_msg()
        for p in (self.odom, self.odom2, self.odom3):
            o = Odometry(); o.header.stamp, o.header.frame_id, o.child_frame_id = st, "odom", "base_footprint"
            o.pose.pose.position.x, o.pose.pose.position.y = x, y
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
            o.twist.twist.linear.x, o.twist.twist.angular.z = cmd[1], cmd[2]
            p.publish(o)
        sc = LaserScan(); sc.header.stamp, sc.header.frame_id = st, "laser"; sc.angle_min, sc.angle_max = -math.pi, math.pi
        sc.angle_increment = 2 * math.pi / 359; sc.range_min, sc.range_max, sc.scan_time = .12, 10., .1
        sc.ranges = [2. + .3 * math.cos(i * .021 + x) for i in range(360)]; self.scan.publish(sc)


def main(out_dir: Path):
    import rclpy
    from limo_dist_msgs.msg import CmdEnvelope, EdgeHeartbeat
    from limo_dist_msgs.srv import OpenSession
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    out_dir.mkdir(parents=True, exist_ok=False)
    env = MovingEnv("x")
    env.send_nav = False
    env.nav_node.destroy_publisher(env.nav_pub)  # 장치의 자체 writer 제거 → Edge Gate만 /fleet/nav_cmd_vel writer
    be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    cl = rclpy.create_node("edge_session_client")
    pub = cl.create_publisher(CmdEnvelope, "/edge/cmd_envelope", be)
    tokens = []
    cl.create_subscription(EdgeHeartbeat, "/edge/heartbeat", lambda m: tokens.append((m.token, time.monotonic())), be)
    open_cli = cl.create_client(OpenSession, "/edge/open_session")
    env.ex.add_node(cl)
    state = {"seq": 0, "sid": 0, "gen": 0, "send": False}

    def send(vx):
        m = CmdEnvelope()
        state["seq"] += 1
        m.session_id, m.generation, m.seq = state["sid"], state["gen"], state["seq"]
        m.echo_token = tokens[-1][0] if tokens else 0
        m.ttl_ms, m.source = 200, CmdEnvelope.SOURCE_NAV2
        m.twist.linear.x = vx
        pub.publish(m)

    cl.create_timer(0.05, lambda: state["send"] and send(0.08))  # Central 20 Hz 명령
    results = []

    def check(name, ok, detail=""):
        results.append({"name": name, "ok": bool(ok), "detail": detail})
        print(("PASS " if ok else "FAIL ") + name + (f" | {detail}" if detail else ""), flush=True)

    def run_case(name, fault):
        with env.lock:
            env.rows.clear()
        env.gate.clear(); env.wd.clear(); env.hb_on = True
        env.make_agent("agent-boot-1", fresh=True)
        gate = subprocess.Popen([str(GATE_BIN), "--ros-args", "-r", "__node:=velocity_smoother", "-p", "output_topic:=/fleet/nav_cmd_vel"],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        st = Stack(True)
        try:
            auth = rig.wait(lambda: env.wd.get("state") == "MOTION_AUTHORIZED" and env.gate.get("_t"), 40)
            check(f"{name}: stack authorized", auth, env.wd.get("state"))
            if not auth:
                return
            req = OpenSession.Request()
            req.session_id = int(time.time() * 1000) & 0xFFFFFFFFFF
            fut = open_cli.call_async(req)
            rig.wait(lambda: fut.done(), 5)
            r = fut.result()
            state.update(sid=req.session_id, gen=r.generation, seq=0)
            time.sleep(0.1)
            m = CmdEnvelope(); state["seq"] += 1
            m.session_id, m.generation, m.seq, m.nonce, m.ttl_ms = state["sid"], state["gen"], state["seq"], r.nonce, 200
            m.echo_token = tokens[-1][0]
            pub.publish(m)
            time.sleep(0.2)
            state["send"] = True
            moving = rig.wait(lambda: env.nonzero_since(time.monotonic() - 0.3), 5)
            check(f"{name}: motion reaches driver through full chain", moving, f"driver nonzero rows={len(env.nonzero_since(0))}")
            if not moving:
                return
            time.sleep(1.5)
            pre = env.nonzero_since(time.monotonic() - 0.5)
            check(f"{name}: actively driving right before fault (>=5 nonzero in 0.5 s)", len(pre) >= 5,
                  f"{len(pre)} nonzero rows; gate={env.gate.get('status')}")
            if len(pre) < 5:
                return  # 장애 전에 이미 멈춰 있으면 이후 판정은 의미가 없다(무효 시험으로 남김)
            t_f = time.monotonic()
            if fault == "edge_kill":
                gate.send_signal(signal.SIGKILL)
            elif fault == "central_stop":
                state["send"] = False
            elif fault in ("motion_watchdog", "stall_detector_node"):
                pid = st.pid_of(fault)
                os.kill(pid, signal.SIGKILL)
            time.sleep(3.0)
            last = env.last_nonzero()
            lat = (last - t_f) * 1000 if last and last > t_f else 0.0
            late = env.nonzero_since(t_f + 0.6)
            check(f"{name}: no nonzero command reaches driver after fault (+0.6 s)", not late,
                  f"last nonzero {lat:.0f} ms after fault; late rows={len(late)}; gate={env.gate.get('status')} "
                  f"faults={env.gate.get('fault_reasons') or env.gate.get('reasons')}; wd={env.wd.get('state')}")
            results[-1]["stop_latency_ms"] = round(lat, 1)
        finally:
            state["send"] = False
            if gate.poll() is None:
                gate.send_signal(signal.SIGINT)
                try:
                    gate.wait(5)
                except subprocess.TimeoutExpired:
                    gate.kill()
            st.stop()
            time.sleep(1.5)

    for name, fault in (("F1 edge gate SIGKILL", "edge_kill"), ("F2 central stops", "central_stop"),
                        ("F3 motion watchdog SIGKILL", "motion_watchdog"), ("F4 safety gate SIGKILL", "stall_detector_node")):
        run_case(name, fault)
    bad = [r for r in results if not r["ok"]]
    (out_dir / "result.json").write_text(json.dumps({"passed": len(results) - len(bad), "failed": len(bad), "results": results,
                                                    "note": "mock driver; vendor limo_base/STM32/motor not tested"}, indent=1))
    print(f"CHAIN_RESULT {'PASS' if not bad else 'FAIL'} {len(results) - len(bad)}/{len(results)}", flush=True)
    env.close()
    return 0 if not bad else 1


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] == "--launch":
        launch_child(sys.argv[2] == "unlocked")
    else:
        sys.exit(main(Path(sys.argv[1])))
