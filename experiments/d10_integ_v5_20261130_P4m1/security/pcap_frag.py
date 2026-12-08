"""pcap_lite 기록의 IP 조각 분석(헤더만): 첫 조각(offset 0, MF)의 UDP 목적 포트·길이와 시각 구간을 센다.
포트 해석(도메인 d, 참가자 p): 7400+250*d 기준으로 metatraffic unicast = base+10+2p, user unicast = base+11+2p."""
import collections
import json
import struct
import sys

DOMAIN = 220
BASE = 7400 + 250 * DOMAIN
f = open(sys.argv[1], 'rb')
f.read(24)
first_t = None
frag_ids, groups, timeline, total = {}, collections.Counter(), collections.Counter(), collections.Counter()
sizes = {}
while True:
    r = f.read(16)
    if len(r) < 16:
        break
    sec, usec, cap, orig = struct.unpack('<IIII', r)
    d = f.read(cap)
    if len(d) < 34 or d[12:14] != b'\x08\x00' or d[23] != 17:
        continue
    t = sec + usec * 1e-6
    first_t = first_t or t
    ip = d[14:]
    ihl = (ip[0] & 15) * 4
    flags = struct.unpack('>H', ip[6:8])[0]
    src = '.'.join(map(str, ip[12:16]))
    total[src] += orig
    if not flags & 0x3FFF:
        continue
    timeline[(src, int((t - first_t) // 5) * 5)] += 1
    if flags & 0x1FFF == 0:                       # 첫 조각: UDP 헤더가 있다
        sport, dport, ulen = struct.unpack('>HHH', ip[ihl:ihl + 6])
        off = dport - BASE
        kind = 'meta' if off >= 10 and (off - 10) % 2 == 0 else ('user' if off >= 11 else 'multicast/other')
        groups[(src, sport, kind)] += 1      # 송신 포트는 ss_end.txt의 프로세스와 대응시킨다
        lo, hi = sizes.get((src, sport, kind), (ulen - 8, ulen - 8))
        sizes[(src, sport, kind)] = (min(lo, ulen - 8), max(hi, ulen - 8))      # UDP 페이로드[B]
res = {'fragmented_datagrams_by_src_sport_kind__count_min_max': [[list(k), v, *sizes[k]] for k, v in sorted(groups.items())],
       'fragment_packets_by_src_5s': [[list(k), v] for k, v in sorted(timeline.items())][:80]}
print(json.dumps(res))
