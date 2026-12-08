"""veth 패킷 캡처 요약(tcpdump -s 96, IPv4/UDP 헤더만 필요). 출력: 방향별 바이트·패킷 수, IP 조각 수, UDP 데이터그램 최대 길이, 평균 Mbit/s.
원시 PointCloud(초당 약 5 MB)나 원시 Depth(초당 약 7.7 MB)가 링크를 넘으면 Edge→Central 처리량에 바로 드러난다."""
import json
import struct
import sys

with open(sys.argv[1], 'rb') as f:
    head = f.read(24)
    endian = '<' if head[:4] in (b'\xd4\xc3\xb2\xa1', b'\x4d\x3c\xb2\xa1') else '>'
    res = {'packets': 0, 'ip_fragments': 0, 'max_udp_payload': 0, 'by_source': {}}
    first = last = None
    while True:
        rec = f.read(16)
        if len(rec) < 16:
            break
        sec, sub, caplen, origlen = struct.unpack(endian + 'IIII', rec)
        data = f.read(caplen)
        if len(data) < 34 or data[12:14] != b'\x08\x00':
            continue
        ip = data[14:]
        ihl = (ip[0] & 0x0F) * 4
        total = struct.unpack('>H', ip[2:4])[0]
        frag = struct.unpack('>H', ip[6:8])[0]
        res['packets'] += 1
        if frag & 0x3FFF:
            res['ip_fragments'] += 1
        src = '.'.join(map(str, ip[12:16]))
        s = res['by_source'].setdefault(src, {'bytes': 0, 'packets': 0})
        s['bytes'] += total
        s['packets'] += 1
        if ip[9] == 17 and not frag & 0x1FFF and len(ip) >= ihl + 8:
            res['max_udp_payload'] = max(res['max_udp_payload'], struct.unpack('>H', ip[ihl + 4:ihl + 6])[0] - 8)
        t = sec + sub * 1e-6
        first = t if first is None else first
        last = t
    dur = (last - first) if first and last and last > first else 0
    res['duration_s'] = round(dur, 2)
    for s in res['by_source'].values():
        s['mean_mbit_s'] = round(s['bytes'] * 8 / dur / 1e6, 3) if dur else None
print(json.dumps(res, indent=1))
