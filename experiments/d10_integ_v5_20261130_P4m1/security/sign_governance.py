"""SROS2 기본 거버넌스를 바꿔 같은 permissions CA로 다시 서명한다(키 파일은 openssl에 경로로만 넘기고 읽지 않는다).
사용: sign_governance.py <keystore> <rtps: NONE|SIGN|ENCRYPT> <기본 metadata> <기본 data> [출력 사본 [개별 보호를 끌 DDS 토픽 패턴...]]
'*' 토픽 규칙의 보호 수준과 도메인의 rtps 보호 수준만 바꾼다. 참가 제어(join access control), 미인증 거부, 토픽 읽기·쓰기
접근 제어는 항상 켠 채로 둔다."""
import re, shutil, subprocess, sys
from pathlib import Path
ks, rtps, meta, data = Path(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4]
src = (ks / 'enclaves/governance.xml').read_text()
for tag, val in (('rtps_protection_kind', rtps), ('metadata_protection_kind', meta), ('data_protection_kind', data)):
    src, n = re.subn(r'<%s>[A-Z_]+</%s>' % (tag, tag), '<%s>%s</%s>' % (tag, val, tag), src)
    assert n == 1, tag
for must in ('<allow_unauthenticated_participants>false<', '<enable_join_access_control>true<', '<enable_read_access_control>true<', '<enable_write_access_control>true<'):
    assert must in src, must
# 선택: 대용량 센서 토픽은 개별(submessage·payload) 보호만 끈다. 참가자 인증·읽기/쓰기 접근 제어·RTPS 서명은 그대로다.
# 근거: 2.6.12 실측(p07)에서 토픽 개별 보호 + 1200 B 분할은 링크 전송량이 약 3배가 됐다. 한계: 인증·인가를 통과한 다른 내부
# 참가자가 RTPS 수준에서 이 토픽을 위조하는 것은 이 설정으로 막지 못한다(문서의 잔여 위험).
if len(sys.argv) > 6:
    rules = ''.join('''<topic_rule>
                    <topic_expression>%s</topic_expression>
                    <enable_discovery_protection>true</enable_discovery_protection>
                    <enable_liveliness_protection>true</enable_liveliness_protection>
                    <enable_read_access_control>true</enable_read_access_control>
                    <enable_write_access_control>true</enable_write_access_control>
                    <metadata_protection_kind>NONE</metadata_protection_kind>
                    <data_protection_kind>NONE</data_protection_kind>
                </topic_rule>
                ''' % t for t in sys.argv[6:])
    assert src.count('<topic_access_rules>') == 1
    src = src.replace('<topic_access_rules>', '<topic_access_rules>\n                ' + rules)
(ks / 'enclaves/governance.xml').write_text(src)
subprocess.run(['openssl', 'smime', '-sign', '-text', '-in', str(ks / 'enclaves/governance.xml'), '-signer', str(ks / 'public/permissions_ca.cert.pem'),
                '-inkey', str(ks / 'private/permissions_ca.key.pem'), '-out', str(ks / 'enclaves/governance.p7s')], check=True, capture_output=True)
if len(sys.argv) > 5:
    shutil.copyfile(ks / 'enclaves/governance.xml', sys.argv[5])
print('governance signed: rtps=%s metadata=%s data=%s' % (rtps, meta, data))
