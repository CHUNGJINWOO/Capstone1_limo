"""늦게 참여한 DDS 참가자의 시간선(읽기 전용). Edge→Central 캡처(pcap_lite 형식)에서 **메타데이터만** 읽는다.

출력하는 것: 주입 뒤 상대 시각, 참가자 별칭, RTPS 하위 메시지 종류, 보호되지 않는 내장 엔티티 ID, 길이. 페이로드·키·인증서·토큰
바이트는 읽어도 출력·저장하지 않는다. 원본은 읽기 전용으로 열고 사본을 만들지 않는다.
사용: rtps_join.py <실행 폴더> <link.pcap> <주입 명령 이름>"""
import json
import struct
import sys
from collections import Counter, OrderedDict
from pathlib import Path

NAMES = {0x00: 'PAD?', 0x01: 'PAD', 0x06: 'ACKNACK', 0x07: 'HEARTBEAT', 0x08: 'GAP', 0x09: 'INFO_TS', 0x0c: 'INFO_SRC', 0x0e: 'INFO_DST',
         0x12: 'NACKFRAG', 0x13: 'HBFRAG', 0x15: 'DATA', 0x16: 'DATAFRAG', 0x30: 'SEC_BODY', 0x31: 'SEC_PREFIX', 0x32: 'SEC_POSTFIX',
         0x33: 'SRTPS_PREFIX', 0x34: 'SRTPS_POSTFIX'}
# 평문으로 보이는 내장 엔티티 ID(DDS-Security 규격의 예약값). 그 밖은 '기타'로만 센다.
ENTITIES = {b'\x00\x01\x00\xc2': 'SPDP', b'\xff\x01\x01\xc2': 'SPDP_SECURE', b'\x00\x02\x01\xc3': 'AUTH_HANDSHAKE',
            b'\xff\x02\x02\xc3': 'CRYPTO_TOKEN', b'\x00\x00\x03\xc2': 'SEDP_PUB', b'\x00\x00\x04\xc2': 'SEDP_SUB',
            b'\xff\x00\x03\xc2': 'SEDP_PUB_SECURE', b'\xff\x00\x04\xc2': 'SEDP_SUB_SECURE', b'\x00\x02\x00\xc2': 'LIVELINESS',
            b'\xff\x02\x00\xc2': 'LIVELINESS_SECURE'}


def packets(path):
    """pcap_lite 형식(표준 pcap, 앞 96 B만, 벽시각). 양방향. 잘린 하위 메시지는 보이는 만큼만 해석한다."""
    with open(path, 'rb') as f:
        if f.read(24)[:4] != b'\xd4\xc3\xb2\xa1':
            raise SystemExit('not classic pcap')
        while True:
            h = f.read(16)
            if len(h) < 16:
                return
            sec, usec, cap, n = struct.unpack('<IIII', h)
            d = f.read(cap)
            if len(d) < 62 or d[12:14] != b'\x08\x00' or d[23] != 17 or (struct.unpack('>H', d[20:22])[0] & 0x1fff):
                continue
            ihl = (d[14] & 15) * 4
            u = d[14 + ihl:]
            r = u[8:]
            if r[:4] != b'RTPS':
                continue
            yield sec + usec * 1e-6, '.'.join(map(str, d[26:30])), bytes(r[8:20]), r[20:], n


def submessages(body):
    i = 0
    while i + 4 <= len(body):
        kind, flags = body[i], body[i + 1]
        size = struct.unpack('<H' if flags & 1 else '>H', body[i + 2:i + 4])[0]
        if size == 0 and kind not in (0x01, 0x09):
            size = len(body) - i - 4
        yield kind, body[i + 4:i + 4 + size]
        i += 4 + size


def label(kind, data):
    name = NAMES.get(kind, 'K%02x' % kind)
    ent = None
    if kind in (0x15, 0x16):
        ent = ENTITIES.get(bytes(data[8:12]), 'user_or_other') if len(data) >= 12 else 'truncated'
    elif kind in (0x06, 0x07, 0x08):
        ent = ENTITIES.get(bytes(data[4:8]), 'user_or_other') if len(data) >= 8 else 'truncated'
    return name if ent is None else '%s:%s' % (name, ent)


def main():
    run, pcap, command = Path(sys.argv[1]), sys.argv[2], sys.argv[3]
    edge_ip = sys.argv[4] if len(sys.argv) > 4 else '10.77.0.2'
    ev = [line.split(' ', 1) for line in (run / 'events.txt').read_text().splitlines()]
    t_inj = next(float(t) for t, c in ev if c.strip() == command)
    net = [json.loads(x) for x in (run / 'net_status.jsonl.events').read_text().splitlines()]
    det = [e for e in net if e.get('t_wall', 0) > t_inj and (e.get('event') in ('clock_gate', 'sensor_block'))]
    seen, rows, other = set(), {}, []
    ips = Counter()
    for t, src, prefix, body, n in packets(pcap):
        subs = list(submessages(body))
        labels = [label(k, d) for k, d in subs]
        ips[src] += 1
        if src == edge_ip:
            if prefix not in seen:
                seen.add(prefix)
                if t >= t_inj - 0.05:
                    rows[prefix] = []
            if prefix in rows:
                rows[prefix].append((t, labels, n))
        else:
            dst = next((bytes(d[:12]) for k, d in subs if k == 0x0e and len(d) >= 12), None)
            if dst in rows:
                other.append((t, dst, labels, n))
    print('run=%s inject=%s rtps_packets_by_src=%s edge_prefixes=%d new_after_inject=%d' % (
        run.name, command, dict(ips), len(seen), len(rows)))
    print(' net events after inject: %s' % ['+%.3f %s %s' % (e['t_wall'] - t_inj, e.get('event'), e.get('reason')) for e in det[:3]])
    horizon = (det[0]['t_wall'] - t_inj + 0.3) if det else 6.0
    for k, (p, r) in enumerate(rows.items()):
        print(' participant N%d: edge_packets=%d first=+%.3f' % (k + 1, len(r), r[0][0] - t_inj))
        firsts, c_firsts = OrderedDict(), OrderedDict()
        for t, subs, n in r:
            for s in subs:
                firsts.setdefault(s, t - t_inj)
        for t, dst, subs, n in other:
            if dst == p:
                for s in subs:
                    c_firsts.setdefault(s, t - t_inj)
        print('   edge->central first: ' + ' | '.join('%s +%.3f' % (s, t) for s, t in firsts.items()))
        print('   central->it   first: ' + ' | '.join('%s +%.3f' % (s, t) for s, t in c_firsts.items()))
        line = {}
        for t, subs, n in r:
            if t - t_inj <= horizon:
                key = int((t - t_inj) / 0.25) * 0.25
                line.setdefault(key, Counter())['+'.join(s for s in subs if s.split(':')[0] not in ('INFO_TS', 'INFO_DST'))[:90] or 'info'] += 1
        for key in sorted(line):
            print('   [+%.2f] %s' % (key, '  '.join('%s x%d' % (s, c) for s, c in line[key].most_common(6))))


if __name__ == '__main__':
    main()
