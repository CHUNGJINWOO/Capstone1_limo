"""실행 직후 그래프 점검(P07R) 단위 시험 — ROS 없이 `ros2` CLI 출력을 흉내 낸 실행기로 판정 규칙만 확인한다.

확인하는 것: (1) 가상 구동 경로의 토픽별 허용 소비자(claude-02 실측·정정: /cmd_vel_locked=sim_drive_timeout, /sim/drive_cmd=gz_bridge)
(2) 허용 밖 소비자·실제 드라이버 노드는 BLOCK (3) 이 실행의 노드(witness)가 안 보이면 '없음'을 믿지 않고 UNVERIFIED.
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from limo_profile import preflight as PF  # noqa: E402


def fake_execf(nodes, topics):
    """nodes: 노드 이름 목록, topics: {토픽: (pubs, subs)} → `ros2 node list`·`ros2 topic info -v` 출력 흉내."""
    def run(argv, timeout):
        if argv[:3] == ["ros2", "node", "list"]:
            return 0, "\n".join("/" + n for n in nodes)
        if argv[:3] == ["ros2", "topic", "info"]:
            t = argv[-1]
            if t not in topics:
                return 1, ""
            pubs, subs = topics[t]
            out = []
            for n in pubs:
                out += [f"Node name: {n}", "Endpoint type: PUBLISHER"]
            for n in subs:
                out += [f"Node name: {n}", "Endpoint type: SUBSCRIPTION"]
            return 0, "\n".join(out)
        return 1, ""
    return run


PLAN = {"runner": "simulation", "services": [], "witness_nodes": ["edge_command_gate", "sim_drive_timeout"],
        "virtual_cmd_consumers": {"/cmd_vel": [], "/cmd_vel_locked": ["sim_drive_timeout"], "/sim/drive_cmd": ["gz_bridge"]},
        "tf_authority": {}, "map_publisher": None}
EFF = {"contract": {"derived": {"motor_path": "none"}}}


def p07(nodes, topics):
    res = PF.runtime(fake_execf(nodes, topics), PLAN, EFF, [], retries=1)
    return next(r for r in res if r["code"] == "P07R")


class P07Runtime(unittest.TestCase):
    NODES = ["edge_command_gate", "stall_detector_node", "sim_drive_timeout", "gz_bridge"]

    def test_distributed_sim_virtual_path_is_allowed(self):
        r = p07(self.NODES, {"/cmd_vel_locked": (["stall_detector_node"], ["sim_drive_timeout"]),
                             "/sim/drive_cmd": (["sim_drive_timeout"], ["gz_bridge"])})
        self.assertEqual(r["status"], "OK", r)

    def test_unlisted_consumer_on_virtual_topic_blocks(self):
        r = p07(self.NODES + ["rogue"], {"/cmd_vel_locked": (["stall_detector_node"], ["sim_drive_timeout", "rogue"])})
        self.assertEqual(r["status"], "BLOCK", r)

    def test_ros_cmd_vel_consumer_blocks_in_distributed_sim(self):
        r = p07(self.NODES, {"/cmd_vel": (["stall_detector_node"], ["gz_bridge"])})
        self.assertEqual(r["status"], "BLOCK", "분산 sim에서 ROS /cmd_vel 소비자는 0이어야 한다(claude-02 실측)")

    def test_relay_bypass_variant_blocks(self):
        # GZ_DRIVE_TIMEOUT_S=0 변형: 시간 제한 중계 없이 gz_bridge가 /cmd_vel_locked를 직접 구독 → 분산 sim에서 허용하지 않는다
        r = p07(self.NODES, {"/cmd_vel_locked": (["stall_detector_node"], ["gz_bridge"])})
        self.assertEqual(r["status"], "BLOCK", r)

    def test_real_driver_node_blocks(self):
        r = p07(self.NODES + ["limo_base_node"], {"/limo_driver/cmd_vel": ([], ["limo_base_node"])})
        self.assertEqual(r["status"], "BLOCK", r)

    def test_absence_is_not_trusted_without_witness(self):
        r = p07(["some_other_node"], {})
        self.assertEqual(r["status"], "UNVERIFIED", "이 실행의 노드를 못 보면 '드라이버 없음'을 OK로 판정하지 않는다")


if __name__ == "__main__":
    unittest.main()
