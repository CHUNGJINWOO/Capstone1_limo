"""실행 관리 시험 — 중복 실행, 도메인 충돌, 프로파일 전환, 부분 실패, 비정상 종료, 다른 프로세스 보호, 누수 검사.

실제 ROS 노드 대신 `sleep` 같은 더미 서비스를 쓴다(실행 관리 로직만 검증). 단 holder·netns(unshare -rn)·nsenter·잠금(flock)·
/proc 소유권 검사는 실제 그대로 동작한다. 실행 폴더는 임시 디렉터리, 도메인 잠금은 레지스트리의 claude-01 netns 대역(231·232)을 쓴다.
"""
import copy
import json
import os
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from limo_profile import config as C  # noqa: E402
from limo_profile import plans as PL  # noqa: E402
from limo_profile import preflight as PF  # noqa: E402
from limo_profile import runner as R  # noqa: E402

B = C.load_bundle()
QUIET = lambda *a, **k: None  # noqa: E731


class Base(unittest.TestCase):
    services = [{"name": "a", "cmd": ["bash", "-c", "sleep 300"], "ready": {"after_s": 0.5}, "stop_rank": 2}]

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="limoctl_test_")
        bag = Path(self.tmp, "bag")
        bag.mkdir()
        (bag / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n")
        self.host = {"paths": {"run_root": str(Path(self.tmp, "runs")), "replay_bag": str(bag)}}
        self._orig_plan, self._orig_rt = PL.build_plan, PF.runtime
        PL.build_plan = self.dummy_plan
        PF.runtime = lambda execf, plan, eff, pids, retries=3: [PF._r("P07R", "stub", "OK", "runtime_graph")]
        self.runs = []

    def tearDown(self):
        for d in self.runs:
            if d and Path(d, "run_meta.json").exists() and R.Run(d).meta().get("state") not in ("STOPPED", "FAILED"):
                R.down(d, QUIET)
        PL.build_plan, PF.runtime = self._orig_plan, self._orig_rt

    def dummy_plan(self, eff, host, domains, run_dir):
        env = PL._ros_env(eff, list(domains.values())[0], run_dir, host)
        svcs = [dict(copy.deepcopy(s), env=env, role="single", motor="none") for s in self.services]
        return {"profile": eff["contract"]["profile"], "runner": "mock_edge", "services": svcs, "notes": [], "domains": domains,
                "tf_authority": {}, "map_publisher": eff["contract"]["config"]["algorithm"]["map_publisher"]}

    def up(self, profile="mock", sets=None, replace=None):
        rc, d = R.up(profile, B, (), sets or {}, self.host, replace=replace, out=QUIET, ready_timeout=5)
        self.runs.append(d)
        return rc, d


class Lifecycle(Base):
    def test_up_status_down_without_leaks(self):
        rc, d = self.up()
        self.assertEqual(rc, 0)
        st = R.status(d)
        self.assertEqual(st["state"], "RUNNING")
        self.assertTrue(all(s["alive"] for s in st["services"]))
        self.assertEqual(st["profile"], "mock")
        self.assertEqual(len(st["config_hash"]), 64)
        pids = R.marked_pids(R.Run(d).id)
        self.assertTrue(pids)
        self.assertEqual(R.down(d, QUIET), 0)
        self.assertEqual(R.marked_pids(R.Run(d).id), [])
        self.assertEqual(json.loads(Path(d, "leak_check.json").read_text())["remaining"], [])
        self.assertTrue(PF.lock_is_free("robot-limo1"))
        self.assertTrue(PF.lock_is_free("domain-231"))

    def test_duplicate_run_same_robot_blocked(self):
        rc, d = self.up()
        self.assertEqual(rc, 0)
        rc2, d2 = self.up()
        self.assertEqual(rc2, 2, "같은 로봇의 두 번째 실행은 preflight P09에서 막혀 아무것도 시작하지 않는다")
        self.assertIsNone(d2)

    def test_domain_pool_exhaustion(self):
        rc1, d1 = self.up()
        rc2, d2 = self.up(sets={"robot.robot_id": "limo2"})
        self.assertEqual((rc1, rc2), (0, 0))
        doms = {R.Run(d1).meta()["domains"]["single"], R.Run(d2).meta()["domains"]["single"]}
        self.assertEqual(doms, {231, 232})
        rc3, d3 = self.up(sets={"robot.robot_id": "limo3"})
        self.assertEqual(rc3, 2, "승인된 도메인(231·232)이 모두 사용 중이면 P05 BLOCK")

    def test_profile_switch_stops_old_run_first(self):
        rc, d = self.up("mock")
        self.assertEqual(rc, 0)
        old_id = R.Run(d).id
        rc2, d2 = self.up("replay", replace=str(d))
        self.assertEqual(rc2, 0)
        self.assertEqual(R.Run(d).meta()["state"], "STOPPED")
        self.assertEqual(R.marked_pids(old_id), [])
        self.assertEqual(R.status(d2)["state"], "RUNNING")

    def test_replace_refuses_non_limoctl_directory(self):
        rc, d = self.up("mock", replace=self.tmp)
        self.assertEqual(rc, 4, "limoctl 실행이 아닌 폴더를 '정지'하려 하지 않는다")


class Failures(Base):
    def test_partial_start_failure_cleans_only_this_run(self):
        self.services = [{"name": "a", "cmd": ["bash", "-c", "sleep 300"], "ready": {"after_s": 0.5}},
                         {"name": "b", "cmd": ["bash", "-c", "exit 7"], "ready": {"after_s": 1.0}}]
        rc, d = self.up()
        self.assertEqual(rc, 3)
        m = R.Run(d).meta()
        self.assertEqual(m["state"], "FAILED")
        self.assertIn("b", m["reason"])
        self.assertEqual(R.marked_pids(R.Run(d).id), [])
        self.assertTrue(PF.lock_is_free("robot-limo1"))

    def test_abnormal_exit_is_reported_as_degraded(self):
        self.services = [{"name": "a", "cmd": ["bash", "-c", "sleep 300"], "ready": {"after_s": 0.5}},
                         {"name": "b", "cmd": ["bash", "-c", "sleep 1.5"], "ready": {"after_s": 0.5}}]
        rc, d = self.up()
        self.assertEqual(rc, 0)
        time.sleep(2.5)
        st = R.status(d)
        self.assertEqual(st["state"], "DEGRADED")
        self.assertFalse(next(s for s in st["services"] if s["name"] == "b")["alive"])

    def test_post_start_block_is_fail_closed(self):
        PF.runtime = lambda *a, **k: [PF._r("P07R", "stub", "BLOCK", "runtime_graph", "실제 모터 경로 발견(모의)")]
        rc, d = self.up()
        self.assertEqual(rc, 3)
        self.assertEqual(R.Run(d).meta()["state"], "FAILED")
        self.assertEqual(R.marked_pids(R.Run(d).id), [])


class Protection(Base):
    def test_foreign_processes_are_never_signalled(self):
        foreign = subprocess.Popen(["sleep", "300"], start_new_session=True)  # 같은 명령이지만 표식 없음(다른 사용자·에이전트 대역)
        try:
            rc, d = self.up()
            self.assertEqual(rc, 0)
            procs = json.loads(Path(d, "processes.json").read_text())
            # (1) 기록이 다른 프로세스를 가리키게 된 경우(PID 재사용 흉내): 시작 시각이 다르다
            procs.append({"name": "reused", "pid": foreign.pid, "pgid": foreign.pid, "starttime": 1, "stop_rank": 1})
            # (2) 시작 시각까지 같아도 우리 표식이 없으면 건드리지 않는다
            procs.append({"name": "nomarker", "pid": foreign.pid, "pgid": foreign.pid, "starttime": R.starttime(foreign.pid), "stop_rank": 1})
            Path(d, "processes.json").write_text(json.dumps(procs))
            self.assertEqual(R.down(d, QUIET), 0)
            self.assertIsNone(foreign.poll(), "표식이 없는 프로세스가 종료됨")
        finally:
            foreign.kill()
            foreign.wait()

    def test_escaped_grandchild_is_found_by_marker_and_cleaned(self):
        # 자식이 setsid로 프로세스 그룹을 벗어나도 환경 표식은 물려받는다 → 누수 검사가 찾는다
        self.services = [{"name": "a", "cmd": ["bash", "-c", "setsid sleep 300 & sleep 300"], "ready": {"after_s": 0.8}}]
        rc, d = self.up()
        self.assertEqual(rc, 0)
        self.assertEqual(R.down(d, QUIET), 0)
        lc = json.loads(Path(d, "leak_check.json").read_text())
        self.assertGreaterEqual(len(lc["found"]), 1, "그룹 밖으로 나간 손자 프로세스를 찾아야 한다")
        self.assertEqual(lc["remaining"], [])


class PortChecks(unittest.TestCase):
    def test_udp_band_occupied_blocks_host_lo_profiles(self):
        eff = C.build_effective("mock", B, (), {}, {})
        eff = copy.deepcopy(eff)
        eff["contract"]["config"]["transport"]["netns_isolation"] = False  # host_lo 격리 가정(claude-02 대역 방식)
        lo, _ = PF.dds_port_band(100)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", lo + 1))
        try:
            r = PF._p06(eff, {"single": 100}, B["profiles"]["profiles"]["mock"], B, None)
            self.assertEqual(r["status"], "BLOCK", r)
        finally:
            s.close()
        r = PF._p06(eff, {"single": 100}, B["profiles"]["profiles"]["mock"], B, None)
        self.assertEqual(r["status"], "OK", r)


if __name__ == "__main__":
    unittest.main()
