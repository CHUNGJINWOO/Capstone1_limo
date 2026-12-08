"""설정 계약 단위 시험 — 정상 프로파일, 타입·누락·모르는 키, 비호환 조합, 안전 override 시도, 해시 재현성, 비밀 분리.

실행: python3 -s -m unittest discover -s scripts/distributed/limoctl/tests -v
외부 상태(ROS·네트워크·프로세스)를 건드리지 않는다. 설정 파일은 원본을 읽기만 하고, 변형은 메모리 사본으로 한다.
"""
import copy
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from limo_profile import config as C  # noqa: E402
from limo_profile import plans as PL  # noqa: E402

B = C.load_bundle()


def build(profile, sets=None, overlays=(), host=None, bundle=B):
    return C.build_effective(profile, bundle, overlays, sets or {}, host)


def errors(profile, sets=None, overlays=(), bundle=B):
    try:
        build(profile, sets, overlays, bundle=bundle)
    except C.ConfigError as e:
        return e.errors
    return []


class NormalProfiles(unittest.TestCase):
    def test_available_and_plan_only_profiles_validate(self):
        for p in ("mock", "replay", "simulation", "real_onboard_locked", "real_distributed_locked"):
            with self.subTest(p=p):
                e = build(p)
                self.assertEqual(e["contract"]["derived"]["allow_motor_drive"], "false", "어떤 프로파일도 검증 단계에서 구동 경로를 열지 않는다")
                self.assertEqual(len(e["contract_hash"]), 64)

    def test_drive_profiles_do_not_validate_without_issuer_and_stay_blocked(self):
        for p in ("real_onboard_drive", "real_distributed_drive"):
            with self.subTest(p=p):
                self.assertTrue(any("approval_issuer" in x for x in errors(p)))
                self.assertEqual(B["profiles"]["profiles"][p]["status"], "blocked")

    def test_drive_profile_with_issuer_still_has_closed_motor_path(self):
        e = build("real_onboard_drive", {"safety.approval_issuer": 9101})
        self.assertEqual(e["contract"]["derived"]["allow_motor_drive"], "false", "drive 선택만으로 allow_motor_drive가 'true'가 되지 않는다")
        self.assertTrue(e["contract"]["derived"]["blocked_by"])


class SchemaErrors(unittest.TestCase):
    def test_wrong_type_with_unit_in_value(self):
        errs = errors("mock", {"safety.edge_gate.cmd_timeout_ms": "200 ms"})
        self.assertTrue(any("TYPE_RANGE" in x and "cmd_timeout_ms" in x for x in errs), errs)

    def test_missing_key(self):
        b = copy.deepcopy(B)
        del b["defaults"]["sensor"]["imu"]["rate_hz"]
        self.assertIn("MISSING_KEY: sensor.imu.rate_hz", errors("mock", bundle=b))

    def test_unknown_key_typo(self):
        errs = errors("mock", {"safety.edge_gate.max_vx_ms": 0.1})
        self.assertTrue(any(x.startswith("UNKNOWN_KEY: safety.edge_gate.max_vx_ms") for x in errs), errs)

    def test_nan_zero_negative_timing(self):
        for k, v in (("safety.edge_gate.cmd_timeout_ms", 0), ("safety.edge_gate.latch_after_ms", -5),
                     ("sensor.lidar.rate_hz", float("nan")), ("robot.track_m", float("inf"))):
            with self.subTest(k=k, v=v):
                self.assertTrue(errors("mock", {k: v}), f"{k}={v}가 통과됨")

    def test_unregistered_approval_issuer_rejected(self):
        self.assertTrue(any("issuers" in x for x in errors("mock", {"safety.approval_issuer": 5555})))

    def test_sim_drive_timeout_zero_or_looser_rejected(self):
        self.assertTrue(errors("simulation", {"safety.sim_drive_timeout_ms": 0}))
        self.assertTrue(any("SAFETY_FLOOR" in x for x in errors("simulation", {"safety.sim_drive_timeout_ms": 500})))

    def test_distributed_sim_plan_passes_drive_timeout_and_records_central_job(self):
        e = build("simulation", {"compute.mode": "distributed"})
        plan = PL.build_plan(e, {"paths": {"dist_sim_root": "/x/dist_sim"}}, {"edge": 231, "central": 232}, "/tmp/r")
        d = next(s for s in plan["services"] if s["name"] == "dist_sim_delegate")
        self.assertEqual(d["env"]["GZ_DRIVE_TIMEOUT_S"], "0.2")
        self.assertEqual(plan["jobs"][0]["env"]["STAGE"], "slam")
        self.assertFalse(next(s for s in plan["services"] if s["name"] == "central_autonomy")["available"])

    def test_bool_is_not_a_number(self):
        self.assertTrue(errors("mock", {"resource.min_cpu_cores": True}))


class Compatibility(unittest.TestCase):
    def test_incompatible_algorithm_and_sensor(self):
        errs = errors("mock", {"algorithm.odometry": "f5_improved", "sensor.imu.enabled": False})
        self.assertTrue(any("IMU" in x for x in errs), errs)

    def test_frontier_needs_nav2_and_slam(self):
        self.assertTrue(any("frontier" in x for x in errors("simulation", {"algorithm.frontier.enabled": True})))

    def test_depth_codec_needs_depth_sensor(self):
        self.assertTrue(any("depth" in x for x in errors("mock", {"media.depth_codec": "rvl"})))

    def test_single_map_publisher(self):
        self.assertTrue(errors("simulation", {"algorithm.map_publisher": "amcl"}))

    def test_rmw_zenoh_not_a_runtime_choice_yet(self):
        self.assertTrue(any("rmw_zenoh_cpp" in x for x in errors("mock", {"transport.rmw": "rmw_zenoh_cpp"})))

    def test_real_profile_requires_watchdog_in_loop(self):
        self.assertTrue(any("watchdog_in_loop" in x for x in errors("real_onboard_locked", {"safety.watchdog_in_loop": False})))

    def test_cp_g09_reverse_or_no_margin_blocked_when_edge_gate_in_path(self):
        e1 = errors("real_distributed_locked", {"algorithm.nav2.velocity_override.min_vx_m_s": -0.1})
        e2 = errors("real_distributed_locked", {"algorithm.nav2.velocity_override.max_vx_m_s": 0.15})  # 상한과 같음 = 마진 없음
        self.assertTrue(any("ALGO_LIMITS" in x and "후진" in x for x in e1), e1)
        self.assertTrue(any("ALGO_LIMITS" in x and "마진" in x for x in e2), e2)

    def test_cp_g09_onboard_is_warning_only(self):
        e = build("simulation", {"algorithm.nav2.enabled": True, "algorithm.nav2.velocity_override.min_vx_m_s": -0.1})
        self.assertTrue(any("ALGO_LIMITS" in w for w in e["warnings"]))


class SafetyOverride(unittest.TestCase):
    def test_loosening_is_rejected_from_any_layer(self):
        for k, v in (("safety.edge_gate.max_vx_m_s", 0.3), ("safety.edge_gate.min_vx_m_s", -0.1),
                     ("safety.edge_gate.cmd_timeout_ms", 500), ("safety.edge_gate.max_cmd_age_ms", 800),
                     ("safety.velocity_margin.vx_m_s", 0.0)):
            with self.subTest(k=k):
                errs = errors("mock", {k: v})
                self.assertTrue(any(x.startswith("SAFETY_FLOOR") and k in x for x in errs), errs)

    def test_loosening_via_overlay_file_is_rejected_too(self):
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
            f.write("safety:\n  edge_gate:\n    max_wz_rad_s: 1.0\n")
        errs = errors("mock", overlays=[f.name])
        self.assertTrue(any("SAFETY_FLOOR" in x and "overlay" in x for x in errs), errs)

    def test_tightening_is_allowed(self):
        e = build("mock", {"safety.edge_gate.max_vx_m_s": 0.1, "safety.edge_gate.cmd_timeout_ms": 200})
        self.assertEqual(e["contract"]["config"]["safety"]["edge_gate"]["max_vx_m_s"], 0.1)
        self.assertEqual(e["provenance"]["safety.edge_gate.max_vx_m_s"], "cli_set")

    def test_fixed_profile_key_cannot_be_overridden(self):
        errs = errors("mock", {"transport.fastdds_shm": True})
        self.assertTrue(any(x.startswith("FIXED_KEY: transport.fastdds_shm") for x in errs), errs)


class Hashing(unittest.TestCase):
    def test_hash_reproducible_and_order_independent(self):
        a = build("mock", {"safety.edge_gate.max_vx_m_s": 0.12, "sensor.lidar.rate_hz": 9.0})
        b = build("mock", {"sensor.lidar.rate_hz": 9.0, "safety.edge_gate.max_vx_m_s": 0.12})
        self.assertEqual(a["contract_hash"], b["contract_hash"])
        self.assertEqual(C.canonical(a["contract"]), C.canonical(b["contract"]))

    def test_host_differences_do_not_change_contract_hash(self):
        edge = build("real_distributed_locked", host={"role": "edge", "paths": {"capstone_install": "/home/ROBOT_USER/ws/install"}, "devices": {"base": "/dev/ttylimo"}})
        cen = build("real_distributed_locked", host={"role": "central", "paths": {"capstone_install": "/home/x/other/install"}})
        self.assertEqual(edge["contract_hash"], cen["contract_hash"])
        self.assertNotEqual(edge["host_hash"], cen["host_hash"])
        self.assertEqual(C.compare_contracts(edge, cen), [])

    def test_real_contract_difference_is_detected(self):
        edge = build("real_distributed_locked")
        # Edge 상한만 낮추면 Nav2 상한(0.14)이 마진을 넘어 CP-G09로 거부된다(그 자체가 올바른 동작) → 둘 다 낮춘 "다른 계약"
        self.assertTrue(errors("real_distributed_locked", {"safety.edge_gate.max_vx_m_s": 0.1}))
        cen = build("real_distributed_locked", {"safety.edge_gate.max_vx_m_s": 0.1, "algorithm.nav2.velocity_override.max_vx_m_s": 0.09})
        diffs = C.compare_contracts(edge, cen)
        self.assertNotEqual(edge["contract_hash"], cen["contract_hash"])
        self.assertTrue(any("max_vx_m_s" in d for d in diffs), diffs)

    def test_contract_includes_interface_versions_and_floor(self):
        c = build("mock")["contract"]
        self.assertEqual(c["interfaces"]["link_frame_version"], "LLK4")
        self.assertEqual(len(c["interfaces"]["edge_contract_source_hash"]), 64)
        self.assertEqual(c["safety_floor_hash"], B["floor_hash"])


class Secrets(unittest.TestCase):
    def test_secret_like_key_in_shared_config_rejected(self):
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
            f.write("robot:\n  agent_token: abc\n")
        self.assertTrue(any("비밀" in x for x in errors("mock", overlays=[f.name])))

    def test_host_secret_must_be_file_reference(self):
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
            f.write("schema: limo.host/1\nsecrets:\n  agent_token: abc\n")
        with self.assertRaises(C.ConfigError):
            C.load_host(f.name)

    def test_secret_values_never_in_effective_config(self):
        with tempfile.NamedTemporaryFile("w", delete=False) as tok:
            tok.write("SUPER-SECRET-VALUE")
        e = build("mock", host={"schema": "limo.host/1", "secrets": {"agent_token_file": tok.name}})
        self.assertNotIn("SUPER-SECRET-VALUE", C.canonical(e))
        self.assertEqual(e["host"]["secret_refs"], {"agent_token_file": "present"})


class Plans(unittest.TestCase):
    def test_mock_plan_passes_effective_safety_to_node(self):
        e = build("mock", {"safety.edge_gate.max_vx_m_s": 0.11})
        plan = PL.build_plan(e, {}, {"single": 231}, "/tmp/x")
        gate = next(s for s in plan["services"] if s["name"] == "edge_command_gate")
        self.assertEqual(gate["params"]["max_vx"], 0.11)
        self.assertIn("max_vx:=0.11", " ".join(gate["cmd"]))
        self.assertEqual(gate["env"]["ROS_DOMAIN_ID"], "231")
        self.assertIn("fastdds_udp_only.xml", gate["env"]["FASTRTPS_DEFAULT_PROFILES_FILE"])

    def test_real_plan_never_opens_motor_path(self):
        for p in ("real_onboard_locked", "real_distributed_locked"):
            plan = PL.build_plan(build(p), {}, {"single": 77, "edge": 77, "central": None}, "/tmp/x")
            joined = " ".join(" ".join(s["cmd"]) for s in plan["services"])
            self.assertIn("allow_motor_drive:=false", joined)
            self.assertNotIn("allow_motor_drive:=true", joined)
            self.assertTrue(all(s.get("available") is False for s in plan["services"]), "이 노트북에서 실차 서비스는 실행 불가로 표시")


if __name__ == "__main__":
    unittest.main()
