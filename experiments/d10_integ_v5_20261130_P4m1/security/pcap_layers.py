"""pcap_lite 기록(헤더만)에서 한 송신 주소의 UDP 데이터그램을 용도별로 나눠 크기·조각을 센다.
포트(도메인 220, 참가자 p): metatraffic unicast = 7400+250*220+10+2p(발견·인증 핸드셰이크), user unicast = +11+2p(사용자 데이터).
사용: pcap_layers.py <pcap> <송신 IP>. 데이터그램 크기는 첫 조각의 UDP 길이 필드(헤더 8 B 제외)다."""
import json
import struct
import sys

BASE = 7400 + 250 * 220
f = open(sys.argv[1], 'rb')
f.read(24)
res = {k: {'datagrams': 0, 'fragmented_datagrams': 0, 'max_udp_payload': 0, 'over_1252': 0} for k in ('meta', 'user', 'other')}
res['ip_fragment_packets'] = 0
while True:
    r = f.read(16)
    if len(r) < 16:
        break
    cap = struct.unpack('<IIII', r)[2]
    d = f.read(cap)
    if len(d) < 42 or d[12:14] != b'\x08\x00' or d[23] != 17:
        continue
    ip = d[14:]
    if '.'.join(map(str, ip[12:16])) != sys.argv[2]:
        continue
    flags = struct.unpack('>H', ip[6:8])[0]
    res['ip_fragment_packets'] += bool(flags & 0x3FFF)
    if flags & 0x1FFF:                      # 뒤 조각에는 UDP 헤더가 없다
        continue
    ihl = (ip[0] & 15) * 4
    dport, ulen = struct.unpack('>HH', ip[ihl + 2:ihl + 6])
    off = dport - BASE
    k = 'other' if not 10 <= off < 250 else ('meta' if off % 2 == 0 else 'user')
    s = res[k]
    s['datagrams'] += 1
    s['fragmented_datagrams'] += bool(flags & 0x2000)
    s['max_udp_payload'] = max(s['max_udp_payload'], ulen - 8)
    s['over_1252'] += ulen - 8 > 1252          # MTU 1280 - IP 20 - UDP 8
print(json.dumps(res))
