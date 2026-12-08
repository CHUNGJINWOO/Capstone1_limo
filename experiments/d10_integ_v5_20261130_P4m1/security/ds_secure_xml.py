"""Discovery Server용 Fast DDS XML 생성(보안/비보안). 출력 파일에는 키 '경로'만 들어가고 키 내용은 읽지 않는다.

왜 XML인가: ROS 2의 SROS2 설정(ROS_SECURITY_*)은 rmw를 쓰는 ROS 노드에만 적용된다. fast-discovery-server는 rmw를 거치지 않는
순수 Fast DDS 참가자라, 같은 CA의 인증서·거버넌스를 참가자 PropertyPolicy로 직접 넣어야 보안 발견(secure discovery)에 참여한다.
전송 설정은 기존 D2 결합 프로파일(UDPv4 전용, maxMessageSize 1200)과 같게 둔다.
사용: ds_secure_xml.py <출력.xml> <주소> <포트> [enclave 디렉터리(비우면 비보안)]
"""
import sys
from pathlib import Path

import os

out, addr, port = sys.argv[1], sys.argv[2], int(sys.argv[3])
# 서버 참가자의 도메인. SROS2 거버넌스·권한은 도메인 번호에 묶이므로 보안 서버는 클라이언트와 같은 번호를 선언해야 한다.
domain = int(os.environ.get('DS_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID', '0')))
msg = int(os.environ.get('DS_MAX_MESSAGE', '1200'))     # 0이면 Fast DDS 기본 전송
enclave = Path(sys.argv[4]).resolve() if len(sys.argv) > 4 else None

props = ''
if enclave:
    # 파일 이름은 SROS2(ros2 security)가 enclave에 만드는 표준 이름이다.
    uri = lambda name: 'file://%s' % (enclave / name)
    pairs = [('dds.sec.auth.plugin', 'builtin.PKI-DH'),
             ('dds.sec.auth.builtin.PKI-DH.identity_ca', uri('identity_ca.cert.pem')),
             ('dds.sec.auth.builtin.PKI-DH.identity_certificate', uri('cert.pem')),
             ('dds.sec.auth.builtin.PKI-DH.private_key', uri('key.pem')),
             ('dds.sec.access.plugin', 'builtin.Access-Permissions'),
             ('dds.sec.access.builtin.Access-Permissions.permissions_ca', uri('permissions_ca.cert.pem')),
             ('dds.sec.access.builtin.Access-Permissions.governance', uri('governance.p7s')),
             ('dds.sec.access.builtin.Access-Permissions.permissions', uri('permissions.p7s')),
             ('dds.sec.crypto.plugin', 'builtin.AES-GCM-GMAC')]
    props = '<propertiesPolicy><properties>%s</properties></propertiesPolicy>' % ''.join(
        '<property><name>%s</name><value>%s</value></property>' % p for p in pairs)

# 서버 GUID prefix는 ROS_DISCOVERY_SERVER의 서버 ID 0에 대응하는 Fast DDS 고정값이다.
Path(out).write_text('''<?xml version="1.0" encoding="UTF-8"?>
<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"><profiles>
  %s
  <participant profile_name="d5_discovery_server" is_default_profile="true"><domainId>%d</domainId><rtps>
    <prefix>44.53.00.5f.45.50.52.4f.53.49.4d.41</prefix>
    %s
    <builtin>
      <discovery_config><discoveryProtocol>SERVER</discoveryProtocol></discovery_config>
      <metatrafficUnicastLocatorList><locator><udpv4><address>%s</address><port>%d</port></udpv4></locator></metatrafficUnicastLocatorList>
    </builtin>
    %s
  </rtps></participant>
</profiles></dds>
''' % ('<transport_descriptors><transport_descriptor><transport_id>udp</transport_id><type>UDPv4</type><maxMessageSize>%d</maxMessageSize></transport_descriptor></transport_descriptors>' % msg if msg else '',
        domain, '<userTransports><transport_id>udp</transport_id></userTransports><useBuiltinTransports>false</useBuiltinTransports>' if msg else '',
        addr, port, props))
print('wrote', out, 'secure' if enclave else 'plain')
