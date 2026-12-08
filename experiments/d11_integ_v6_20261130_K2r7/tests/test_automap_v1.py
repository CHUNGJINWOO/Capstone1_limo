"""Claude-05 A2 — 자동 맵핑 최소 V1 후보의 단위·정적 시험(ROS 그래프·DDS·Gazebo 실행 없음).

실행(저장소 루트에서, ROS Humble source 뒤): python3 -s -B experiments/d6_automap_v1_plan_20261129_K5m3/tests/test_automap_v1.py
검증 수준: 'unit'·'static'. 아래 시험이 통과해도 실제 Nav2·Frontier 주행·Edge 동작은 확인한 것이 아니다(Gazebo A3·실차는 별도 승인).

시험 묶음(사용자 A2 요구 → 클래스)
  1. Frontier 목표 직렬화·중복 방지            → GateFrontierTest, P1SourceTest
  2. 이전 목표 취소 증거                       → GateFrontierTest(종료 확인 전 새 목표 없음, CANCEL_UNCONFIRMED)
  3. 안전 승인 부재 시 이동 차단               → GateFrontierTest, GateLatchTest
  4. ICP not_ready·위치 추정 저하              → GateDegradeTest
  5. 센서·TF 장애                              → GateDegradeTest
  6. PAUSE·RESUME·STOP 계약                    → GateMappingContractTest, GateLatchTest
  7. 기존 launch 동작 유지                      → LaunchCompatTest, LaunchP1Test
  8. SLAM·AMCL map→odom 중복 발행 방지          → SingleMapOwnerTest
  + D6-HOOK-1 배포 프로파일 시작 거부           → DeployGuardTest, StartupGuardTest, EntryOrderTest
"""
import ast
import hashlib
import importlib.util
import os
import stat
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
EXP = HERE.parent                                      # experiments/d6_automap_v1_plan_20261129_K5m3
CAND = EXP / 'candidate'
F8 = EXP.parent / 'd5_clk_4c_fix_20261129_F8n6' / 'candidate'     # 비교 기준(읽기만)
# [통합 U5r8, Claude-03] P1 Frontier 소스·실행 파일은 복사하지 않고 Claude-05 폴더(K5m3)에서 **읽기만** 한다. 원본과 다른 곳은 이 두 경로뿐.
P1_ROOT = EXP.parent / 'd6_automap_v1_plan_20261129_K5m3' / 'frontier_p1'
P1_BIN = P1_ROOT / 'bin' / 'explore'
P1_SHA256 = 'b5701c1c46912317ce2d8862323ace122bf8276e119fcd5f74da24cc4491bb07'   # Codex 빌드, p1/SHA256SUMS와 같은 값
sys.path[:0] = [str(HERE), str(CAND / 'gate'), str(CAND / 'edge_link')]

import deploy_guard                                                   # noqa: E402
from test_d5_unit import GoalGate, kinds, path, req, result_of, safety, state   # noqa: E402  (f8 시험의 정상 증거를 그대로 쓴다)
from goal_gate_core import ACTIVE, CANCEL_UNCONFIRMED, IDLE, Request  # noqa: E402

T0 = 100.0


# ---------------------------------------------------------------- 목표 게이트(맵핑·Frontier) 공통 준비
class _GateBase(unittest.TestCase):
    """목표 게이트 순수 로직. 실시간 SLAM 지도(live) + 정상 증거(mock 프로파일)에서 시작한다."""

    def setUp(self):
        self.g = GoalGate()
        self.t = T0
        self.g.update(state(), self.t)

    def arm(self):
        self.g.arm_request('admin', 'c1', self.t)
        self.assertIsNotNone(self.g.arm, self.g.last_reject)

    def start_mapping(self):
        self.arm()
        self.assertIn('explore', kinds(self.g.mapping_op('start', self.t)))
        self.assertEqual(self.g.mapping, 'RUNNING')

    def frontier(self, rid, x=1.5, y=1.0):
        return Request(rid, 'frontier', x, y, 0.0)

    def drive_frontier(self, rid, x=1.5, y=1.0):
        """Frontier 목표 1건을 계획 → Nav2 전송(ACTIVE)까지 진행하고 토큰을 돌려준다."""
        a = self.g.request(self.frontier(rid, x, y), self.t)
        self.assertEqual(kinds(a), ['result', 'plan'], a)
        tx, ty = a[-1][2], a[-1][3]
        a = self.g.on_path(a[-1][1], True, path(b=(tx, ty)), self.t)
        self.assertEqual(self.g.state, ACTIVE, a)
        return a[-1][1]

    def still(self, dt=1.2):
        """정지 증거(odom 신선 + 1 s 이상 정지)를 넣는다. PAUSE/STOP 완료의 근거."""
        self.t += dt
        return self.g.update(state(motion={'stationary_s': dt, 'odom_age_s': 0.05}), self.t)


class GateFrontierTest(_GateBase):
    def test_frontier_rejected_without_arm_and_mapping(self):
        # 안전 승인(arm)·맵핑 시작 없이는 Frontier 목표가 Nav2로 가지 않는다.
        self.assertEqual(result_of(self.g.request(self.frontier('f0'), self.t))[1], 'MAPPING_NOT_RUNNING')
        self.assertIn('DRIVE_NOT_AUTHORIZED', str(self.g.mapping_op('start', self.t)))
        self.assertIsNone(self.g.goal)

    def test_single_active_goal_and_terminal_before_next(self):
        self.start_mapping()
        token = self.drive_frontier('f1')
        # 활성 목표가 있는 동안 새 Frontier 요청: 바로 계획하지 않고 이전 목표 취소를 먼저 요청한다(한 칸 대기).
        a = self.g.request(self.frontier('f2', 1.0, 2.5), self.t)
        self.assertIn('cancel_nav', kinds(a))
        self.assertNotIn('plan', kinds(a))
        # 대기 중 또 다른 요청이 오면 이전 대기 요청은 무효(PREEMPTED) — 큐가 쌓이지 않는다.
        a = self.g.request(self.frontier('f3', 1.0, 2.0), self.t)
        self.assertNotIn('plan', kinds(a))
        self.assertEqual(self.g.requests['f2']['outcome'], 'INVALIDATED')
        # Nav2의 실제 종료(CANCELED)가 와야 다음 요청이 '재검증 대상'으로 풀린다.
        a = self.g.on_nav_result(token, 'CANCELED', self.t)
        self.assertIn('replay_frontier', kinds(a))
        self.assertEqual(self.g.state, IDLE)

    def test_duplicate_request_id_is_not_reexecuted(self):
        self.start_mapping()
        self.drive_frontier('dup')
        before = self.g.goal.token
        a = self.g.request(self.frontier('dup'), self.t)
        self.assertEqual(kinds(a), ['result'])                 # 이전 판정만 돌려주고 계획·취소를 만들지 않는다
        self.assertEqual(self.g.goal.token, before)

    def test_cancel_unconfirmed_blocks_new_goals_and_resume(self):
        self.start_mapping()
        self.drive_frontier('f1')
        self.g.mapping_op('pause', self.t)                     # 일시 정지 → 활성 목표 취소 요청
        self.assertEqual(self.g.mapping, 'PAUSE_REQUESTED')
        self.t += self.g.p.cancel_timeout + 0.1                # 종료 결과가 오지 않은 채 시한 초과
        self.g.update(state(), self.t)
        self.assertEqual(self.g.state, CANCEL_UNCONFIRMED)
        self.assertEqual(result_of(self.g.request(req('op1'), self.t))[1], 'CANCEL_UNCONFIRMED')
        # [V6] 정지 우회 수정(S2all) 뒤에는 '확인된 PAUSED가 아님'이 먼저 걸린다. 취소 미확인에서도 RESUME은 거부된다.
        self.assertIn("'mapping_rejected', 'op': 'resume', 'code': 'NOT_PAUSED'", str(self.g.mapping_op('resume', self.t)))
        self.assertNotEqual(self.g.mapping, 'PAUSED')          # 취소 미확인 상태에서 '정지됨'으로 넘어가지 않는다
        self.still()
        self.assertNotEqual(self.g.mapping, 'PAUSED')          # 목표가 남아 있으면(종료 미확인) 정지 증거만으로 PAUSED 아님


class GateMappingContractTest(_GateBase):
    def test_pause_resume_stop_need_evidence(self):
        self.start_mapping()
        self.assertIn('NOT_PAUSED', str(self.g.mapping_op('resume', self.t)))   # RUNNING에서 RESUME 거부
        self.g.mapping_op('pause', self.t)
        self.assertEqual(self.g.mapping, 'PAUSE_REQUESTED')
        self.assertIsNotNone(self.g.save_allowed())             # 정지 증거 전 저장 거부
        self.still()
        self.assertEqual(self.g.mapping, 'PAUSED')
        self.assertIsNone(self.g.save_allowed())
        a = self.g.mapping_op('resume', self.t)
        self.assertIn(('explore', True), a)
        self.assertEqual(self.g.mapping, 'RUNNING')
        self.g.mapping_op('stop', self.t)
        self.assertEqual(self.g.mapping, 'STOP_REQUESTED')
        self.still()
        self.assertEqual(self.g.mapping, 'STOPPED')
        self.assertIsNone(self.g.save_allowed())

    def test_pause_sends_explore_false_and_cancels_frontier(self):
        self.start_mapping()
        token = self.drive_frontier('f1')
        a = self.g.mapping_op('pause', self.t)
        self.assertIn(('explore', False), a)
        self.assertIn('cancel_nav', kinds(a))
        self.g.on_nav_result(token, 'CANCELED', self.t)
        self.still()
        self.assertEqual(self.g.mapping, 'PAUSED')
        # PAUSED 중 Frontier 목표는 거부(이동 없음)
        self.assertEqual(result_of(self.g.request(self.frontier('f2'), self.t))[1], 'MAPPING_NOT_RUNNING')


class GateLatchTest(_GateBase):
    """Safety Gate 래치: 맵핑 정지 → 증거가 돌아와도 자동 재개 없음 → LIMO 해제 + 새 arm + RESUME 순서만 허용."""

    def latched(self):
        return state(edge={'safety': safety(state='STALL_LATCHED', safety_state='STALL_LATCHED', cmd_blocked=True,
                                            fault_latched=True)})

    def test_latch_pauses_and_never_auto_resumes(self):
        self.start_mapping()
        token = self.drive_frontier('f1')
        self.t += 0.1
        a = self.g.update(self.latched(), self.t)
        self.assertIsNone(self.g.arm)                            # 안전 사유 disarm
        self.assertIn(('explore', False), a)
        self.assertIn('cancel_nav', kinds(a))
        self.assertEqual(self.g.mapping, 'PAUSE_REQUESTED')
        self.g.on_nav_result(token, 'CANCELED', self.t)
        # 래치 중 arm·RESUME 거부
        self.g.arm_request('admin', 'c1', self.t)
        self.assertIsNone(self.g.arm)
        self.assertIn('NOT_ARMED', str(self.g.mapping_op('resume', self.t)))
        # 래치가 이어지는 동안 주기 갱신(게이트 노드는 20 Hz) → 대기 중 arm 요청은 시한으로 버려진다.
        end = self.t + self.g.p.arm_timeout + 0.5
        while self.t < end:
            self.t += 0.25
            self.g.update(self.latched(), self.t)
        self.assertIsNone(self.g.arm_pending)
        # LIMO에서 해제된 뒤(증거 정상) — 아무 요청이 없으면 arm·맵핑은 그대로 닫혀 있어야 한다(자동 재개 없음).
        self.t += 0.25
        self.g.update(state(), self.t)
        self.still()
        self.assertIsNone(self.g.arm)
        self.assertEqual(self.g.mapping, 'PAUSED')
        self.assertEqual(result_of(self.g.request(self.frontier('f2'), self.t))[1], 'MAPPING_NOT_RUNNING')
        # 새 arm → RESUME 순서에서만 재개
        self.arm()
        self.assertIn(('explore', True), self.g.mapping_op('resume', self.t))

    def test_stall_pending_blocks_new_goal_but_keeps_active(self):
        self.start_mapping()
        self.drive_frontier('f1')
        pending = state(edge={'safety': safety(state='STALL_PENDING')})
        self.g.update(pending, self.t + 0.1)
        self.assertIsNotNone(self.g.goal)                         # 판정 중(1.5 s)에는 진행 목표 유지(Safety Gate가 판정 권한)
        self.assertIn('EDGE_SAFETY', str(self.g.arm_problem(approval=True)))   # 새 승인은 불가


class GateDegradeTest(_GateBase):
    def test_icp_not_ready_blocks_new_approval_only(self):
        # Safety Gate는 정지 중 ICP 저하를 장애가 아니라 not_ready로 알린다 → 새 arm·새 목표만 막는다.
        from goal_gate_core import edge_problem
        degraded = state(edge={'safety': safety(not_ready=['ICP_DEGRADED'])})
        self.g.update(degraded, self.t)
        self.assertIn('EDGE_SAFETY_NOT_READY', str(edge_problem(degraded, self.g.p, approval=True)))
        self.assertIsNone(edge_problem(degraded, self.g.p, approval=False))       # 지속 판정에는 영향 없음
        self.g.arm_request('admin', 'c1', self.t)
        self.assertIsNone(self.g.arm)
        self.t += self.g.p.arm_timeout + 0.1                    # 주기 갱신이 계속 들어오는 동안 시한이 지나면 거부로 끝난다
        self.g.update(degraded, self.t)
        self.assertIsNone(self.g.arm)
        self.assertIn('EDGE_SAFETY_NOT_READY', str(self.g.last_reject))

    def test_icp_not_ready_does_not_stop_active_goal(self):
        self.start_mapping()
        self.drive_frontier('f1')
        self.g.update(state(edge={'safety': safety(not_ready=['ICP_DEGRADED'])}), self.t + 0.1)
        self.assertIsNotNone(self.g.arm)
        self.assertEqual(self.g.state, ACTIVE)

    def test_icp_latched_failsafe_stops_mapping(self):
        self.start_mapping()
        self.drive_frontier('f1')
        bad = state(edge={'safety': safety(state='FAILSAFE_ICP_DEGRADED', safety_state='FAILSAFE_ICP_DEGRADED',
                                           cmd_blocked=True, fault_latched=True)})
        a = self.g.update(bad, self.t + 0.1)
        self.assertIsNone(self.g.arm)
        self.assertIn(('explore', False), a)

    def test_sensor_loss_disarms(self):
        self.start_mapping()
        self.drive_frontier('f1')
        a = self.g.update(state(central={'sensor_fresh': False}), self.t + 0.1)
        self.assertIsNone(self.g.arm)
        self.assertIn('cancel_nav', kinds(a))
        self.assertEqual(self.g.last_invalidation, 'SENSOR_NOT_FRESH')

    def test_localization_or_tf_loss_disarms_and_blocks_start(self):
        self.start_mapping()
        self.drive_frontier('f1')
        a = self.g.update(state(localization={'ok': False, 'reason': 'TF_MAP_BASE_MISSING'}), self.t + 0.1)
        self.assertIn('cancel_nav', kinds(a))
        self.assertTrue(str(self.g.last_invalidation).startswith('LOCALIZATION_INVALID'))
        g2 = GoalGate()
        g2.update(state(localization={'ok': False, 'reason': 'TF_MAP_BASE_MISSING'}), T0)
        g2.arm_request('admin', 'c1', T0)
        self.assertIn('LOCALIZATION_INVALID', str(g2.mapping_op('start', T0)))

    def test_link_loss_disarms(self):
        self.start_mapping()
        self.drive_frontier('f1')
        self.g.update(state(edge={'link': False}), self.t + 0.1)
        self.assertIsNone(self.g.arm)
        self.assertEqual(self.g.last_invalidation, 'EDGE_LINK_LOST')


# ---------------------------------------------------------------- P1 Frontier 소스·실행 파일(정적)
class P1SourceTest(unittest.TestCase):
    """P1 explore.cpp가 직렬화 계약을 담고 있는지 소스 문구로 확인(동작 확인은 Gazebo A3). 실행 파일은 고정 해시."""

    @classmethod
    def setUpClass(cls):
        cls.src = (P1_ROOT / 'frontier/explore.cpp').read_text()

    def test_binary_hash_pinned(self):
        self.assertEqual(hashlib.sha256(P1_BIN.read_bytes()).hexdigest(), P1_SHA256)

    def test_serialized_contract_in_source(self):
        s = self.src
        self.assertIn('serialize_frontier_goals', s)
        self.assertIn('start_paused', s)
        self.assertIn('if (goal_active_) {', s)                          # 활성 목표 중 새 목표 없음
        self.assertIn('result.goal_id != active_goal_id_', s)             # 이전(선점된) 목표의 늦은 결과 무시
        self.assertIn('FRONTIER_TERMINAL_UNCONFIRMED', s)                 # UNKNOWN 종료 → 정지
        self.assertIn('async_cancel_goal(navigation_goal_handle_)', s)    # 자기 목표만 취소
        self.assertIn('FRONTIER_CANDIDATES_EXHAUSTED', s)                 # 거부 후보만 남음 ≠ 완료
        self.assertIn('requires return_to_init=false', s)
        # 직렬화 모드의 stop()은 전체 취소(async_cancel_all_goals)를 쓰지 않는다: 그 호출은 else 분기에만 있어야 한다.
        stop = s[s.index('void Explore::stop('):s.index('void Explore::resume(')]
        self.assertLess(stop.index('cancelOwnedGoal()'), stop.index('async_cancel_all_goals()'))


# ---------------------------------------------------------------- launch
def _load_launch(root: Path, alias: str):
    spec = importlib.util.spec_from_file_location(alias, root / 'launch/d5_central.launch.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _text(subs):
    return ''.join(getattr(s, 'text', str(s)) for s in subs)


def _summarize(action):
    """launch 동작 하나를 비교 가능한 값으로. Node는 패키지·실행 파일·이름·remap, ExecuteProcess는 명령."""
    from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription
    from launch_ros.actions import Node
    if isinstance(action, Node):
        remaps = [(_text(a), _text(b)) for a, b in (action._Node__remappings or [])]
        return ('Node', action._Node__package, _text(action._Node__node_executable), str(action._Node__node_name), remaps)
    if isinstance(action, ExecuteProcess):
        return ('Exec', [_text(part) for part in action.cmd])
    if isinstance(action, IncludeLaunchDescription):
        return ('Include', [(k if isinstance(k, str) else _text(k), v if isinstance(v, str) else _text(v))
                            for k, v in action.launch_arguments])
    if isinstance(action, GroupAction):
        return ('Group',)
    return (type(action).__name__,)


class _LaunchBase(unittest.TestCase):
    """launch의 setup()을 실제 LaunchContext로 평가한다(노드는 실행하지 않음). nav2:=false라 nav2_bringup 없이 된다."""

    @classmethod
    def setUpClass(cls):
        try:
            from launch import LaunchContext                      # noqa: F401
        except ImportError as exc:                                 # ROS 미source는 '건너뜀'이 아니라 실패로 드러낸다
            raise AssertionError('ROS Humble launch 모듈이 필요합니다(source /opt/ros/humble/setup.bash): %s' % exc)
        cls.new = _load_launch(CAND, 'k5_launch')
        cls.old = _load_launch(F8, 'f8_launch')
        cls.config = EXP.parents[1] / 'capstone_ws/src/limo_capstone/config'

    def run_setup(self, mod, **over):
        from launch import LaunchContext
        ctx = LaunchContext()
        run_dir = Path(tempfile.mkdtemp(prefix='k5_launch_', dir=os.environ.get('K5_TMP') or None))
        args = {'mode': 'gazebo_distributed', 'nav2': 'false', 'explore': 'true', 'plan_only': 'false', 'run_dir': str(run_dir),
                'ipc': str(run_dir / 's'), 'scan_core': '', 'capstone_config': str(self.config), 'tf_audit_executable': '',
                'depth': 'false', 'decoder_executable': '', 'map_yaml': '', 'map_id': '', 'map_version': '',
                'require_safety_status': '', 'nav_profile': 'base', 'amcl_params': '', 'supervision': '', 'clock_sync': '',
                'safety_profile': 'gazebo', 'frontier': 'stock', 'frontier_executable': '', 'frontier_sha256': '',
                # [V3 통합 2026-11-29] 지도 체크포인트 fix1(Claude-05)의 인자. 기본 끔 — f8 launch는 읽지 않는다
                'checkpoint': 'false', 'checkpoint_period_s': '30', 'checkpoint_dir': '',
                'rpp_collision_check': '',                    # [V6] ''=프로파일에 따른 기본값
                'p1_real_field': 'false'}                     # [Claude-05] 실차 P1 선택(기본 끔)
        args.update(over)
        for k, v in args.items():
            ctx.launch_configurations[k] = v
        return mod.setup(ctx), run_dir


class LaunchCompatTest(_LaunchBase):
    def test_defaults_only_add_frontier_keys(self):
        def defaults(path):
            tree = ast.parse(path.read_text())
            for node in ast.walk(tree):
                if isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', '') == 'defaults':
                    return ast.literal_eval(node.value)
        old, new = defaults(F8 / 'launch/d5_central.launch.py'), defaults(CAND / 'launch/d5_central.launch.py')
        self.assertEqual({k: v for k, v in new.items() if k not in old},
                         {'frontier': 'stock', 'frontier_executable': '', 'frontier_sha256': '',
                          # [V3 통합] 체크포인트 fix1의 인자(기본 끔)만 더해졌다
                          'checkpoint': 'false', 'checkpoint_period_s': '30', 'checkpoint_dir': '',
                          'rpp_collision_check': '', 'p1_real_field': 'false'})
        self.assertEqual({k: new[k] for k in old}, old)

    def test_collision_check_forced_for_real_profiles(self):
        import yaml
        def follow(**over):
            _, run_dir = self.run_setup(self.new, explore='false', **over)
            return yaml.safe_load((run_dir / 'd5_nav2_params.yaml').read_text())['controller_server']['ros__parameters']['FollowPath']
        self.assertFalse(follow()['use_collision_detection'])                       # gazebo 기본은 이전과 같다
        self.assertTrue(follow(rpp_collision_check='true')['use_collision_detection'])
        for profile in ('real_drive', 'real_no_drive'):
            real = dict(mode='distributed_mapping_locked', safety_profile=profile)
            self.assertTrue(follow(**real)['use_collision_detection'], profile)
            with self.assertRaisesRegex(ValueError, 'RPP_COLLISION_CHECK_REQUIRED'):
                follow(rpp_collision_check='false', **real)
        with self.assertRaisesRegex(ValueError, 'true/false'):
            follow(rpp_collision_check='yes')

    def test_stock_graph_equals_f8_except_deploy_profile(self):
        old, d_old = self.run_setup(self.old)
        new, d_new = self.run_setup(self.new)
        # 실행마다 다른 임시 run_dir과 두 후보의 루트 경로(f8 / 이 폴더)만 같은 표식으로 바꾼다. 나머지는 그대로 비교.
        norm = lambda x, d, root: eval(repr(x).replace(str(d), '<RUN>').replace(str(root), '<CAND>'))   # noqa: S307
        o = [norm(_summarize(a), d_old, F8) for a in old]
        n = [norm(_summarize(a), d_new, CAND) for a in new]
        # [V3 구조 정리] 의도된 차이 ①: 종료 처리기. f8은 감시 대상마다 '그래프 전체 Shutdown' 처리기를 하나씩 두었고(local·gate·Frontier),
        # V3는 수명 정책 처리기 하나(launch/lifecycle_policy.py)만 둔다. 처리기를 뺀 나머지 동작을 그대로 비교한다.
        handler = ('RegisterEventHandler',)
        self.assertEqual(sum(1 for a in o if a == handler), 3)
        self.assertEqual(sum(1 for a in n if a == handler), 1)
        o, n = [a for a in o if a != handler], [a for a in n if a != handler]
        # 의도된 차이 ②: D3 include에 guard_policy:=none(D3 자체의 전체 종료 가드를 끄고 상위 정책을 쓴다)
        n = [('Include', [kv for kv in b[1] if kv != ('guard_policy', 'none')]) if b[0] == 'Include' else b for b in n]
        self.assertEqual(len(o), len(n))
        for a, b in zip(o, n):
            if a[0] == 'Exec' and any('central_local.py' in x for x in a[1]):
                # 유일한 의도된 차이: central_local에 배포 프로파일 전달
                self.assertEqual(b[1], a[1] + ['--deploy-profile', 'gazebo'])
            else:
                self.assertEqual(a, b)
        explore = [x for x in n if x[0] == 'Node' and x[1] == 'explore_lite']
        self.assertEqual(len(explore), 1)
        self.assertTrue(all(dst.startswith('/d5/gate/frontier/navigate_to_pose/') for _, dst in explore[0][4]))

    def test_misconfiguration_is_rejected(self):
        with self.assertRaises(ValueError):
            self.run_setup(self.new, frontier='p2')
        with self.assertRaises(ValueError):
            self.run_setup(self.new, frontier='p1', explore='false')
        with self.assertRaises(ValueError):
            self.run_setup(self.new, frontier_executable=str(P1_BIN))       # stock인데 실행 파일 지정


class LaunchP1Test(_LaunchBase):
    def p1(self, exe=str(P1_BIN), sha=P1_SHA256):
        actions, run_dir = self.run_setup(self.new, frontier='p1', frontier_executable=exe, frontier_sha256=sha)
        return [_summarize(a) for a in actions], run_dir

    def test_p1_command_goes_only_to_gate(self):
        acts, run_dir = self.p1()
        cmds = [a[1] for a in acts if a[0] == 'Exec' and a[1] and a[1][0] == str(P1_BIN)]
        self.assertEqual(len(cmds), 1)
        cmd = cmds[0]
        for need in ('__node:=explore_node', 'serialize_frontier_goals:=true', 'start_paused:=true',
                     'return_to_init:=false', 'use_sim_time:=true'):
            self.assertIn(need, cmd)
        remaps = [c for c in cmd if 'navigate_to_pose/_action/' in c]
        self.assertEqual(len(remaps), 5)
        self.assertTrue(all(':=/d5/gate/frontier/navigate_to_pose/_action/' in r for r in remaps))
        self.assertFalse([a for a in acts if a[0] == 'Node' and a[1] == 'explore_lite'])     # 두 구현 동시 실행 없음
        rec = (run_dir / 'frontier_selection.json').read_text()
        self.assertIn(P1_SHA256, rec)

    def test_p1_rejects_bad_hash_path_and_symlink(self):
        with self.assertRaises(ValueError):
            self.p1(sha='0' * 64)
        with self.assertRaises(ValueError):
            self.p1(sha='')
        with self.assertRaises(ValueError):
            self.p1(exe='frontier_p1/bin/explore')                           # 상대 경로
        d = Path(tempfile.mkdtemp(prefix='k5_link_', dir=os.environ.get('K5_TMP') or None))
        link = d / 'explore'
        link.symlink_to(P1_BIN)
        with self.assertRaises(ValueError):
            self.p1(exe=str(link))

    def test_p1_is_sim_only(self):
        # 실시간 시계 맵핑 프로파일(distributed_mapping_locked, real_no_drive)에서는 P1 선택 자체를 거부한다.
        with self.assertRaises(ValueError) as cm:
            self.run_setup(self.new, mode='distributed_mapping_locked', safety_profile='real_no_drive', frontier='p1',
                           frontier_executable=str(P1_BIN), frontier_sha256=P1_SHA256)
        self.assertIn('FRONTIER_P1_SIM_ONLY', str(cm.exception))

    def _real(self, **over):
        args = {'mode': 'distributed_mapping_locked', 'safety_profile': 'real_no_drive', 'frontier': 'p1',
                'frontier_executable': str(P1_BIN), 'frontier_sha256': P1_SHA256, 'nav_profile': 'o6', 'p1_real_field': 'true'}
        args.update(over)
        return self.run_setup(self.new, **args)

    def test_p1_real_field_opt_in(self):
        import yaml
        for profile in ('real_no_drive', 'real_drive'):
            actions, run_dir = self._real(safety_profile=profile)
            cmds = [a[1] for a in map(_summarize, actions) if a[0] == 'Exec' and a[1] and a[1][0] == str(P1_BIN)]
            self.assertEqual(len(cmds), 1, profile)
            for need in ('serialize_frontier_goals:=true', 'start_paused:=true', 'use_sim_time:=false'):
                self.assertIn(need, cmds[0])
            self.assertEqual(len([c for c in cmds[0] if ':=/d5/gate/frontier/navigate_to_pose/_action/' in c]), 5)
            self.assertIn('"real_field": true', (run_dir / 'frontier_selection.json').read_text())
            nav = yaml.safe_load((run_dir / 'd5_nav2_params.yaml').read_text())
            self.assertIs(nav['controller_server']['ros__parameters']['FollowPath']['use_collision_detection'], True)

    def test_p1_real_field_conditions(self):
        cases = [({'nav_profile': 'base'}, 'P1_REAL_FIELD_REQUIRES_NAV_PROFILE_O6'),
                 ({'rpp_collision_check': 'false'}, 'RPP_COLLISION_CHECK_REQUIRED'),
                 ({'safety_profile': 'development'}, 'P1_REAL_FIELD_PROFILE'),
                 ({'safety_profile': 'mock'}, 'P1_REAL_FIELD_PROFILE'),
                 ({'frontier': 'stock', 'frontier_executable': '', 'frontier_sha256': ''}, 'P1_REAL_FIELD_REQUIRES_FRONTIER_P1'),
                 ({'mode': 'gazebo_distributed', 'safety_profile': 'gazebo'}, 'P1_REAL_FIELD_ON_SIM_CLOCK'),
                 ({'p1_real_field': 'yes'}, 'p1_real_field'),
                 ({'p1_real_field': 'false'}, 'FRONTIER_P1_SIM_ONLY'),
                 ({'frontier_sha256': '0' * 64}, 'FRONTIER_P1_SHA256_MISMATCH')]
        for over, code in cases:
            with self.assertRaises(ValueError, msg=str(over)) as cm:
                self._real(**over)
            self.assertIn(code, str(cm.exception), str(over))
        with self.assertRaises(ValueError) as cm:                          # explore 없이 실차 선택만 준 경우
            self._real(explore='false', frontier='stock', frontier_executable='', frontier_sha256='')
        self.assertIn('P1_REAL_FIELD_REQUIRES', str(cm.exception))

    def test_p1_saved_map_rejected(self):
        d = Path(tempfile.mkdtemp(prefix='k5_map_', dir=os.environ.get('K5_TMP') or None))
        (d / 'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n'
                                    'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
        with self.assertRaises(ValueError) as cm:
            self.run_setup(self.new, mode='gazebo_navigation', map_yaml=str(d / 'map.yaml'), frontier='p1',
                           frontier_executable=str(P1_BIN), frontier_sha256=P1_SHA256)
        self.assertIn('저장 지도 모드', str(cm.exception))


# ---------------------------------------------------------------- map→odom 단일 소유
class SingleMapOwnerTest(unittest.TestCase):
    def test_each_mode_has_exactly_one_owner(self):
        import yaml
        profiles = yaml.safe_load((CAND / 'central/central_remaps.yaml').read_text())['profiles']
        for name, p in profiles.items():
            self.assertIn(p['map_owner'], ('slam_toolbox', 'amcl'), name)

    def test_replay_launch_branches_are_exclusive(self):
        src = (CAND / 'central/central_replay.launch.py').read_text()
        tree = ast.parse(src)
        branch = None
        for node in ast.walk(tree):
            if isinstance(node, ast.If) and "owner == 'slam_toolbox'" in ast.unparse(node.test):
                branch = node
        self.assertIsNotNone(branch)
        body, orelse = ast.unparse(ast.Module(branch.body, [])), ast.unparse(ast.Module(branch.orelse, []))
        self.assertIn('async_slam_toolbox_node', body)
        self.assertNotIn('nav2_amcl', body)
        self.assertIn('nav2_amcl', orelse)
        self.assertNotIn('slam_toolbox', orelse.replace("'slam_toolbox'", ''))
        self.assertIn('map_owner:={owner}', src)                            # tf_audit가 소유자 외 map→odom 발행을 감시
        self.assertIn("raise ValueError('저장 지도 모드에서 Frontier는 사용하지 않습니다')", src)

    def test_tf_audit_rejects_other_dynamic_publishers(self):
        src = (CAND / 'central/tf_audit.cpp').read_text()
        self.assertIn('map_owner must be amcl or slam_toolbox', src)
        self.assertIn('node != (odom ? "d3_ingress" : map_owner_)', src)


# ---------------------------------------------------------------- D6-HOOK-1
class DeployGuardTest(unittest.TestCase):
    P = staticmethod(deploy_guard.problems)

    def test_omitted_profile_is_real_drive(self):
        self.assertEqual(self.P(None, {}, {}), [])
        for feat in ('sim_clock', 'assume_synced', 'allow_synthetic_clock'):
            out = self.P(None, {feat: True}, {})
            self.assertEqual(len(out), 1, feat)
            self.assertIn('profile=real_drive', out[0])

    def test_real_profiles_forbid_every_test_feature(self):
        for prof in deploy_guard.REAL_PROFILES:
            self.assertTrue(self.P(prof, {'sim_clock': True}, {}))
            self.assertTrue(self.P(prof, {'assume_synced': True}, {}))
            self.assertTrue(self.P(prof, {'allow_synthetic_clock': True}, {}))
            self.assertTrue(self.P(prof, {}, {'D5_TEST_STARTUP_STALL': 'central_net'}))
            self.assertTrue(self.P(prof, {}, {'D5_TEST_EVENT_DELAY_MS': '5'}))
            self.assertTrue(self.P(prof, {}, {'D5_TEST_NEW_HOOK': '1'}))      # 앞으로 생길 D5_TEST_* 도 접두어로 막힌다
            self.assertTrue(self.P(prof, {}, {}, ['x', '--ros-args', '-p', 'use_sim_time:=true']))
            self.assertTrue(self.P(prof, {}, {}, ['x', '--ros-args', '--param', 'central_net:use_sim_time:=True']))
            self.assertTrue(self.P(prof, {}, {'D5_STARTUP_TIMEOUT_S': '3600'}))
            self.assertEqual(self.P(prof, {}, {'D5_STARTUP_TIMEOUT_S': '10'}), [])   # 더 짧은 한도는 더 엄격 → 허용
            self.assertEqual(self.P(prof, {}, {'D5_CLOCK_TRACE': '1'}), [])         # 진단 기록은 주입이 아님
            self.assertEqual(self.P(prof, {'sim_clock': False}, {}, ['x', '-p', 'use_sim_time:=false']), [])

    def test_all_violations_are_listed(self):
        out = self.P('real_drive', {'sim_clock': True, 'allow_synthetic_clock': True}, {'D5_TEST_X': '1'})
        self.assertEqual(len(out), 3)

    def test_test_profiles_allow_only_listed_features(self):
        self.assertEqual(self.P('gazebo', {'sim_clock': True}, {'D5_TEST_X': '1'}, ['-p', 'use_sim_time:=true']), [])
        self.assertTrue(self.P('gazebo', {'assume_synced': True}, {}))          # Gazebo는 sim 시계를 쓰지 '가정'은 하지 않음
        self.assertEqual(self.P('mock', {'assume_synced': True, 'allow_synthetic_clock': True}, {}), [])
        self.assertTrue(self.P('mock', {'sim_clock': True}, {}))

    def test_unknown_names_and_bad_values(self):
        self.assertIn('UNKNOWN_DEPLOY_PROFILE', self.P('realdrive', {}, {})[0])
        self.assertIn('UNKNOWN_FEATURE', self.P('mock', {'simclock': True}, {})[0])
        for bad in ('abc', '0', '-1', 'nan', 'inf'):
            self.assertTrue(self.P('mock', {}, {'D5_STARTUP_TIMEOUT_S': bad}), bad)

    def test_enforce_exits_78_before_anything(self):
        code = ('import sys; sys.path.insert(0, %r); import deploy_guard; '
                "deploy_guard.enforce('p', None, {'assume_synced': True}, environ={}, argv=[]); print('REACHED')"
                % str(CAND / 'edge_link'))
        r = subprocess.run([sys.executable, '-s', '-B', '-c', code], capture_output=True, text=True, timeout=30)
        self.assertEqual(r.returncode, 78, r.stderr)
        self.assertNotIn('REACHED', r.stdout)
        self.assertIn('DEPLOY_PROFILE_REJECTED', r.stderr)


class StartupGuardTest(unittest.TestCase):
    """시작 멈춤 주입은 배포 검사를 통과한 시험 프로파일에서만. 환경변수만으로는 동작하지 않는다."""

    def run_child(self, enforce_profile):
        pre = ("deploy_guard.enforce('central_net', %r, {}, environ={'D5_TEST_STARTUP_STALL': 'central_net'}, argv=[]); "
               % enforce_profile) if enforce_profile else ''
        code = ('import sys, time; sys.path.insert(0, %r); import deploy_guard, startup_guard; '
                "time.sleep = lambda s: (print('STALL_INJECTED'), sys.exit(0)); "
                + pre + "startup_guard._name = 'central_net'; startup_guard.stage('participant'); print('NO_STALL')")
        env = dict(os.environ, D5_TEST_STARTUP_STALL='central_net')
        return subprocess.run([sys.executable, '-s', '-B', '-c', code % str(CAND / 'edge_link')], capture_output=True,
                              text=True, timeout=30, env=env)

    def test_env_alone_does_not_stall(self):
        r = self.run_child(None)
        self.assertIn('NO_STALL', r.stdout, r.stderr)
        self.assertNotIn('STALL_INJECTED', r.stdout)

    def test_test_profile_still_can_stall(self):
        r = self.run_child('mock')
        self.assertIn('STALL_INJECTED', r.stdout, r.stderr)


class EntryOrderTest(unittest.TestCase):
    """직접 실행 경로: 각 진입점의 main()에서 배포 검사가 ROS 초기화·기동 감시보다 먼저 호출되는가(정적)."""

    FILES = ('central_net.py', 'central_local.py', 'edge_clock_reporter.py', 'edge_watchdog_relay.py')

    def calls_in_main(self, name):
        tree = ast.parse((CAND / 'edge_link' / name).read_text())
        main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
        found = {}
        for node in ast.walk(main):
            if isinstance(node, ast.Call):
                text = ast.unparse(node.func)
                found.setdefault(text, node.lineno)
        return found

    def test_enforce_precedes_rclpy_init(self):
        for name in self.FILES:
            c = self.calls_in_main(name)
            self.assertIn('deploy_guard.enforce', c, name)
            self.assertLess(c['deploy_guard.enforce'], c['rclpy.init'], name)
            if 'startup_guard.arm' in c:
                self.assertLess(c['deploy_guard.enforce'], c['startup_guard.arm'], name)

    def test_injection_reads_are_gated(self):
        src = (CAND / 'edge_link/central_net.py').read_text()
        lines = src.splitlines()
        hits = [i for i, l in enumerate(lines) if "os.environ.get('D5_TEST_" in l or 'os.environ.get(name' in l]
        self.assertEqual(len(hits), 2)
        for i in hits:
            self.assertIn('test_hooks_allowed', '\n'.join(lines[max(0, i - 1):i + 2]), lines[i])

    def test_launch_passes_profile_to_central_local(self):
        self.assertIn("['--deploy-profile', safety.name]", (CAND / 'launch/d5_central.launch.py').read_text())


if __name__ == '__main__':
    unittest.main(verbosity=2)
