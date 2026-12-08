"""4C SROS2 역할 권한의 정적 확인: link_roles → 정책 XML → sros2의 설치 변환(XSLT) → 권한 XML. 키·통신 없음.

설치본의 정책 스키마 검증과 권한 변환을 그대로 쓴다. 이것은 '어떤 권한이 적히는가'의 확인이며, DDS가 실행 중에 거부하는지
(Enforce 시작·거부)는 런타임 시험이 맡는다.
"""
import sys
import tempfile
import unittest
from pathlib import Path

from lxml import etree
from sros2.policy import get_transport_template, load_policy

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'security'))
import make_policy                                              # noqa: E402
from link_roles import ROLES                                    # noqa: E402

HEALTH, RESP, REQ = 'rt/edge/clock_health', 'rt/edge/clock_probe_resp', 'rt/central/clock_probe_req'
INGEST = '/d5/central_clock_ingest'


class PolicyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(tempfile.mkdtemp(prefix='t4c-policy-')) / 'policy.xml'
        path.write_text(make_policy.render(ROLES))
        policy = load_policy(path)                                         # 스키마 검증 포함
        transform = etree.XSLT(etree.parse(get_transport_template('dds', 'permissions.xsl')))
        out = transform(policy)
        cls.rules = {}
        for grant in out.getroot().iter('grant'):
            allowed = {'publish': set(), 'subscribe': set()}
            for rule in grant.iter('allow_rule'):
                for kind in allowed:
                    allowed[kind] |= {t.text for t in rule.findall('%s/topics/topic' % kind)}
            cls.rules[grant.get('name')] = allowed

    def only(self, enclave, kind):
        return self.rules[enclave][kind] - {'ros_discovery_info'}

    def test_ingest_subscribes_clock_evidence_only(self):
        self.assertEqual(self.only(INGEST, 'subscribe'), {HEALTH, RESP, 'rt/parameter_events'})
        self.assertEqual(self.only(INGEST, 'publish'), set())

    def test_central_net_cannot_receive_clock_evidence(self):
        sub, pub = self.only('/d5/central_net', 'subscribe'), self.only('/d5/central_net', 'publish')
        self.assertFalse({HEALTH, RESP} & sub)
        self.assertIn(REQ, pub)
        self.assertFalse({HEALTH, RESP} & pub)

    def test_only_the_reporter_publishes_evidence_and_only_ingest_reads_it(self):
        publishers = {e for e in self.rules if {HEALTH, RESP} & self.rules[e]['publish']}
        readers = {e for e in self.rules if {HEALTH, RESP} & self.rules[e]['subscribe']}
        self.assertEqual((publishers, readers), ({'/d5/edge_clock'}, {INGEST}))
        topics = {t for t in self.only('/d5/edge_clock', 'subscribe') if t.startswith('rt/')}      # 서비스 요청(rq/)은 공통 권한
        self.assertEqual(topics - {'rt/parameter_events'}, {REQ})

    def test_other_roles_keep_common_permissions(self):
        for enclave in self.rules:
            if enclave != INGEST:
                self.assertIn('rt/rosout', self.rules[enclave]['publish'], enclave)

    def test_node_name_matches_the_ingest_source(self):
        source = (ROOT / 'clock_ingest/src/clock_ingest_node.cpp').read_text()
        self.assertIn('Node("%s"' % ROLES[INGEST]['node'], source)
        for off in ('enable_rosout(false)', 'start_parameter_services(false)', 'start_parameter_event_publisher(false)'):
            self.assertIn(off, source)


if __name__ == '__main__':
    unittest.main(verbosity=2)
