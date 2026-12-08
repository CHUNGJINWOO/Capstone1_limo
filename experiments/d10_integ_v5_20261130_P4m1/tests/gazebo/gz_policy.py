"""Gazebo용 SROS2 정책: 링크 역할(security/link_roles.py)에 시뮬레이션 시계 구독을 더하고, 시뮬레이션 전용 enclave /d5/sim을 추가한다.
/d5/sim은 와일드카드 전체 허용이다 — Gazebo 브리지·보조 노드용이며 **실차·링크 정책이 아니다**. 이 enclave 키를 가진 참가자는
모든 topic을 위조할 수 있으므로 Gazebo 결과로 접근 통제를 판정하지 않는다. 사용: gz_policy.py <출력.xml>"""
import copy
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'security'))
from link_roles import ROLES                    # noqa: E402
from make_policy import render                  # noqa: E402

roles = copy.deepcopy(ROLES)
for name in ('/d5/central_net', '/d5/safety_gate'):          # use_sim_time/--sim-clock: /clock 구독이 없으면 시작 중 SIGSEGV
    roles[name]['sub'] = roles[name].get('sub', []) + ['/clock']
roles['/d5/sim'] = {'node': 'd5_sim', 'pub': ['*'], 'sub': ['*'], 'serve': ['*'], 'call': ['*']}
Path(sys.argv[1]).write_text(render(roles))
print('policy', sys.argv[1], len(roles), 'enclaves')
