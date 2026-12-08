"""[현장 2026-11-30] 주소를 제한한 Edge 프로파일에서 **LIMO 내부 공유메모리(SHM) 경로가 쓰이게** 고친 사본을 만든다.

왜 필요한가(F5 실차, f5_175541)
  UDP loopback만 쓰면 원본 영상(수백 KB/장)이 유실되고, 1200 B 분할 writer의 오류가 반복됐다. 가상망 시험의 D5_SHM=1(SHM+UDP)은
  기록상 동작했지만, 현장에서 쓰는 주소 제한 도구(peer_xml_restrict.py, locators 모드)는 defaultUnicastLocatorList에 UDP 주소만 적어
  사용자 데이터가 SHM으로 가지 않았다(격리 비교 B: 수신 0).
무엇을 바꾸는가(원본은 고치지 않고 새 파일)
  defaultUnicastLocatorList **하나만** 뺀다. 그러면 Fast DDS가 전송별 기본 수신 주소(SHM + 허용 목록의 UDP 주소)를 스스로 만든다.
  interfaceWhiteList(보낼 수 있는 인터페이스)와 metatrafficUnicastLocatorList(발견 multicast를 쓰지 않음)는 그대로 둔다.
거부 조건: SHM 전송이 없거나, interfaceWhiteList·metatrafficUnicastLocatorList가 없으면 만들지 않는다(제한이 빠진 파일을 내지 않는다).
사용: python3 -I edge_shm_xml.py <제한된 xml> <출력 xml(없어야 함)>
"""
import sys
import xml.etree.ElementTree as ET

NS = 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'
FRAGMENT_LIMIT = 60000       # [B] UDP 전송 최대 65500 B보다 약 5 kB 작게


def q(tag):
    return '{%s}%s' % (NS, tag)


def convert(src, dst):
    ET.register_namespace('', NS)
    tree = ET.parse(src)
    root = tree.getroot()
    kinds = {(t.findtext(q('transport_id')) or ''): (t.findtext(q('type')) or '') for t in root.iter(q('transport_descriptor'))}
    udp = [t for t in root.iter(q('transport_descriptor')) if t.findtext(q('type')) == 'UDPv4']
    if sorted(kinds.values()) != ['SHM', 'UDPv4']:
        raise SystemExit('SHM과 UDPv4 전송이 하나씩 있어야 한다(찾은 것 %s)' % kinds)
    if udp[0].find(q('interfaceWhiteList')) is None:
        raise SystemExit('interfaceWhiteList가 없다 — 주소 제한을 먼저 적용한다')
    rtps = next(root.iter(q('participant'))).find(q('rtps'))
    if rtps.find(q('builtin')).find(q('metatrafficUnicastLocatorList')) is None:
        raise SystemExit('metatrafficUnicastLocatorList가 없다 — locators 모드로 제한한 파일이어야 한다')
    default = rtps.find(q('defaultUnicastLocatorList'))
    if default is None:
        raise SystemExit('defaultUnicastLocatorList가 없다(이미 바꾼 파일)')
    rtps.remove(default)
    # [11-30 F5] LIMO 내부 영상 writer(이름 있는 프로파일, /camera/…)의 조각 크기에 여유를 둔다. 보안(RTPS 서명)이 걸린 Depth에서
    #   전송 최대치(65500 B)에 꽉 찬 조각이 'Buffer too small'로 실패했다(f5_180325). 거버넌스·권한은 바꾸지 않는다.
    for writer in root.findall(q('data_writer')):
        if writer.get('profile_name', '').startswith('/camera/') and writer.find(q('propertiesPolicy')) is None:
            props = ET.SubElement(ET.SubElement(writer, q('propertiesPolicy')), q('properties'))
            prop = ET.SubElement(props, q('property'))
            ET.SubElement(prop, q('name')).text = 'fastdds.max_message_size'
            ET.SubElement(prop, q('value')).text = str(FRAGMENT_LIMIT)
    with open(dst, 'xb') as fh:
        tree.write(fh, encoding='UTF-8', xml_declaration=True)


if __name__ == '__main__':
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    convert(sys.argv[1], sys.argv[2])
    print('edge shm profile', sys.argv[2])
