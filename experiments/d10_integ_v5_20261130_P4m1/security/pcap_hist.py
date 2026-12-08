"""pcap_lite 기록에서 송신 주소별·목적지별 패킷 크기 분포를 센다(헤더만 사용). 보안 구성의 추가 전송량이 어디서 오는지 보기 위함."""
import collections, json, struct, sys
f = open(sys.argv[1], 'rb'); f.read(24)
h = collections.Counter()
while True:
    r = f.read(16)
    if len(r) < 16: break
    _, _, cap, orig = struct.unpack('<IIII', r); d = f.read(cap)
    if len(d) < 42 or d[12:14] != b'\x08\x00' or d[23] != 17: continue
    ip = d[14:]; ihl = (ip[0] & 15) * 4
    src = '.'.join(map(str, ip[12:16])); dst = '.'.join(map(str, ip[16:20]))
    if struct.unpack('>H', ip[6:8])[0] & 0x1FFF: key = (src, dst, 'frag')
    else:
        dport = struct.unpack('>H', ip[ihl + 2:ihl + 4])[0]
        key = (src, dst, dport, (orig - 42) // 100 * 100)
    h[key] += 1
print(json.dumps([[list(k), v] for k, v in h.most_common(14)]))
