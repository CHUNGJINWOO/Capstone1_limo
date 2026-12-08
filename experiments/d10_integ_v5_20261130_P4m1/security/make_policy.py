"""SROS2 정책 XML 생성기. 사람이 읽을 수 있는 '역할 → 토픽/서비스' 표에서 정책을 만든다(비밀 없음, 공유 가능).

최소 권한 원칙: 역할마다 실제로 만드는 endpoint만 적는다. 모든 노드가 공통으로 만드는 것(rosout, parameter_events, 자기 파라미터
서비스)은 COMMON에 둔다. 목록에 없는 토픽은 Enforce 모드에서 발행·구독 객체 생성 자체가 거부된다.
표기: pub/sub = 토픽 발행/구독, call/serve = 서비스 요청/응답, act_serve/act_call 은 액션이 아니라 액션이 만드는 토픽·서비스를 직접 적는다.
사용: make_policy.py <roles 모듈 이름: probe|link> <출력.xml>
"""
import sys
from pathlib import Path
from xml.sax.saxutils import escape

PARAMS = ['~/describe_parameters', '~/get_parameter_types', '~/get_parameters', '~/list_parameters', '~/set_parameters',
          '~/set_parameters_atomically']
COMMON = {'pub': ['/rosout', '/parameter_events'], 'sub': ['/parameter_events'], 'serve': PARAMS}

PROBE = {
    '/probe/server': {'node': 'probe_server'},
    '/probe/pub': {'node': 'probe_pub', 'pub': ['/probe/topic']},
    '/probe/sub': {'node': 'probe_sub', 'sub': ['/probe/topic']},
    # 인증서는 같은 CA로 유효하지만 시험 토픽 권한이 없는 참가자
    '/probe/noperm_sub': {'node': 'probe_sub', 'sub': ['/probe/other']},
    '/probe/noperm_pub': {'node': 'probe_pub', 'pub': ['/probe/other']},
}


def render(roles):
    out = ['<?xml version="1.0" encoding="UTF-8"?>', '<policy version="0.2.0"><enclaves>']
    for enclave, r in roles.items():
        out.append('<enclave path="%s"><profiles><profile ns="/" node="%s">' % (enclave, r['node']))
        for kind, tag, attr in (('pub', 'topics', 'publish'), ('sub', 'topics', 'subscribe'),
                                ('serve', 'services', 'reply'), ('call', 'services', 'request')):
            shared = COMMON if r.get('common', True) else {}      # 역할이 공통 권한을 끄면 표에 적은 것만 허용한다
            names = sorted(set(shared.get(kind, []) + r.get(kind, [])))
            if not names:
                continue
            item = tag[:-1]
            out.append('<%s %s="ALLOW">%s</%s>' % (tag, attr, ''.join('<%s>%s</%s>' % (item, escape(n), item) for n in names), tag))
        out.append('</profile></profiles></enclave>')
    out.append('</enclaves></policy>')
    return '\n'.join(out) + '\n'


if __name__ == '__main__':
    if sys.argv[1] == 'probe':
        roles = PROBE
    else:
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from link_roles import ROLES as roles
    Path(sys.argv[2]).write_text(render(roles))
    print('policy', sys.argv[2], len(roles), 'enclaves')
