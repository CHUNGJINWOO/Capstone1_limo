"""보존 패킷의 RTPS **헤더만** 읽는다: 참가자 접두별 첫·마지막 시각, 패킷 수, DATA writer ID. 내용·키는 출력하지 않는다.
사용: pcap_headers.py <link.pcap> <기준 시각 epoch>. veth 링크만 담긴 캡처라 Edge 내부(loopback·SHM) 통신은 보이지 않는다."""
import collections
import struct
import sys

ref = float(sys.argv[2])
parts = collections.OrderedDict()
with open(sys.argv[1], 'rb') as f:
    f.read(24)
    while True:
        h = f.read(16)
        if len(h) < 16:
            break
        s, us, inc, _ = struct.unpack('<IIII', h)
        b = f.read(inc)
        t = s + us / 1e6
        if len(b) < 42 or b[12:14] != b'\x08\x00' or b[23] != 17 or struct.unpack('>H', b[20:22])[0] & 0x1fff:
            continue
        r = b[14 + (b[14] & 15) * 4 + 8:]
        if r[:4] != b'RTPS':
            continue
        g = r[8:20].hex()
        e = parts.setdefault(g, {'src': set(), 'first': t, 'last': t, 'n': 0, 'wr': collections.Counter()})
        e['src'].add('.'.join(map(str, b[26:30])))
        e['last'], e['n'] = t, e['n'] + 1
        o = 20
        while o + 4 <= len(r):
            sid, flags = r[o], r[o + 1]
            length = struct.unpack('<H' if flags & 1 else '>H', r[o + 2:o + 4])[0]
            if sid in (0x15, 0x16) and o + 16 <= len(r):
                e['wr'][r[o + 12:o + 16].hex()] += 1
            if length == 0:
                break
            o += 4 + length
for g, e in parts.items():
    print('%s/%s src=%s first=%+.3f last=%+.3f packets=%d data_writers=%s'
          % (g[:8], g[-8:], ','.join(sorted(e['src'])), e['first'] - ref, e['last'] - ref, e['n'], dict(e['wr'].most_common(4))))
