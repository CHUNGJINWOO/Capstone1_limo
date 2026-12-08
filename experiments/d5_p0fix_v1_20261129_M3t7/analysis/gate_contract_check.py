"""SP1 승인 계약과 Safety Gate 판본의 상태 형식 대조(오프라인, ROS 없음). 상태 값은 '정상'으로 채우고 **필드 유무만** 판본을 따른다.
r12 = 시험에 쓴 후보, deployed = 2026-11-27 배포 재구성본, workspace = 현재 capstone_ws 원본. 실차 설치본을 다시 읽지 않았다."""
import re
import sys
from pathlib import Path

N = Path(__file__).resolve().parents[1]
ROOT = N.parents[1]
sys.path[:0] = [str(N / 'candidate/gate'), str(N / 'candidate/edge_link')]
import safety_evidence                                  # noqa: E402
import safety_profile                                   # noqa: E402

GATES = {'r12': ROOT / 'experiments/safety_chain_fix_20261113/candidate_gate_r12/nodes/stall_detector_node.py',
         'deployed': ROOT / 'experiments/overnight_integration_20261127_N9k3/deployed_reconstruct/src/limo_capstone/limo_capstone/stall_detector_node.py',
         'workspace': ROOT / 'capstone_ws/src/limo_capstone/limo_capstone/stall_detector_node.py'}
GOOD = {'state': 'NORMAL', 'safety_state': 'NORMAL', 'cmd_blocked': False, 'fault_latched': False, 'boot_id': 'b' * 32,
        'gate_boot_id': 'b' * 32, 'host_boot_id': 'h' * 32, 'fault_epoch': 1, 'fault_epoch_pending': 0, 'status_seq': 1,
        'published_mono_ns': 1, 'contract_version': 'gate-status/1.2-sim', 'require_operator_unlatch': True,
        'enable_auto_reverse': False, 'cmd_input': {'allowed': [safety_profile.SAFETY_INPUT_WRITER], 'state': 'BOUND'}}
for name, path in GATES.items():
    src = path.read_text()
    have = {k for k in GOOD if re.search(r"""['"]%s['"]\s*:|\b%s\s*=""" % (k, k), src)}
    status = {k: v for k, v in GOOD.items() if k in have}
    st = safety_evidence.SafetyStatus()
    st.feed(status, 0.0)
    snap = st.snapshot(0.0, 1)
    problem = safety_profile._safety(safety_profile.get('real_drive'), {'safety': snap}, 0.0, True)
    print('%-9s missing=%s\n          real_drive approval: %s' % (name, sorted(set(GOOD) - have), problem or 'safety evidence OK'))
