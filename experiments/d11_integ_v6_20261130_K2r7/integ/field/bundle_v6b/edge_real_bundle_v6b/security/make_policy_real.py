"""[d13 초안] 실차 역할 표(link_roles_real.py) → SROS2 정책 XML. security/make_policy.py와 같은 형식이며, 역할에 'nodes' 목록((네임스페이스, 이름[, 추가 권한]))이 있으면
노드마다 프로파일을 만든다(같은 enclave 안의 여러 노드가 각자의 파라미터 서비스를 만들 수 있게). 비밀 없음.
사용: (V6 사본의 security/ 폴더에 두 파일을 복사한 뒤) python3 -I make_policy_real.py <출력.xml>
"""
import sys
from pathlib import Path
from xml.sax.saxutils import escape

sys.path.insert(0, str(Path(__file__).resolve().parent))
from make_policy import COMMON          # noqa: E402  (같은 공통 권한)
from link_roles_real import ROLES       # noqa: E402


def render(roles):
    out = ['<?xml version="1.0" encoding="UTF-8"?>', '<policy version="0.2.0"><enclaves>']
    for enclave, r in roles.items():
        out.append('<enclave path="%s"><profiles>' % enclave)
        for item in r.get('nodes', [('/', r['node'])]):
            ns, node = item[0], item[1]
            extra = item[2] if len(item) > 2 else {}
            out.append('<profile ns="%s" node="%s">' % (ns, node))
            for kind, tag, attr in (('pub', 'topics', 'publish'), ('sub', 'topics', 'subscribe'),
                                    ('serve', 'services', 'reply'), ('call', 'services', 'request')):
                shared = COMMON if r.get('common', True) else {}
                names = sorted(set(shared.get(kind, []) + r.get(kind, []) + extra.get(kind, [])))
                if names:
                    item_tag = tag[:-1]
                    out.append('<%s %s="ALLOW">%s</%s>' % (tag, attr, ''.join('<%s>%s</%s>' % (item_tag, escape(n), item_tag) for n in names), tag))
            out.append('</profile>')
        out.append('</profiles></enclave>')
    out.append('</enclaves></policy>')
    return '\n'.join(out) + '\n'


if __name__ == '__main__':
    Path(sys.argv[1]).write_text(render(ROLES))
    print('policy', sys.argv[1], len(ROLES), 'enclaves')
