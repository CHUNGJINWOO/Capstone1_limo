"""SPDP(참가자 공지) 시각과 목적지 포트(읽기 전용, 메타데이터만). rtps_join.py의 packets()를 쓴다.
사용: rtps_spdp.py <실행 폴더> <link.pcap> <주입 명령>   — edge=10.77.0.1, central=10.77.0.2"""
import struct
import sys
from collections import Counter, OrderedDict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rtps_join as r                                            # noqa: E402


def raw(path):
    with open(path, 'rb') as f:
        f.read(24)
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
            if u[8:12] != b'RTPS':
                continue
            sport, dport = struct.unpack('>HH', u[0:4])
            yield (sec + usec * 1e-6, '.'.join(map(str, d[26:30])), '.'.join(map(str, d[30:34])), sport, dport,
                   bytes(u[16:28]), list(r.submessages(u[28:])))


def main():
    run, pcap, command = Path(sys.argv[1]), sys.argv[2], sys.argv[3]
    ev = [line.split(' ', 1) for line in (run / 'events.txt').read_text().splitlines()]
    t0 = next(float(t) for t, c in ev if c.strip() == command)
    rows = list(raw(pcap))
    born = OrderedDict()
    for t, src, dst, sp, dp, p, subs in rows:
        born.setdefault(p, (t, src))
    new = [p for p, (t, src) in born.items() if src == '10.77.0.1' and t0 - 0.05 <= t <= t0 + 2.0]
    central = [p for p, (t, src) in born.items() if src == '10.77.0.2']
    if not new or len(central) != 1:
        print(run.name, 'new=%d central=%d (분석 불가)' % (len(new), len(central)))
        return
    n1, c = new[0], central[0]

    def spdp(p, lo, hi):
        out = OrderedDict()
        for t, src, dst, sp, dp, q, subs in rows:
            if q == p and lo <= t - t0 <= hi and any(r.label(k, d) == 'DATA:SPDP' for k, d in subs):
                out.setdefault(round(t - t0, 2), set()).add((dst, dp))
        return out

    # central_net이 실제로 듣는 포트: 주입 전에 Edge 참가자들이 central의 prefix를 INFO_DST로 지목해 보낸 목적지 포트
    listen = Counter()
    for t, src, dst, sp, dp, q, subs in rows:
        if src == '10.77.0.1' and t < t0 and any(k == 0x0e and bytes(d[:12]) == c for k, d in subs):
            listen[(dst, dp)] += 1
    a = spdp(n1, -1, 8)
    b = spdp(c, -7, 8)
    ports_new = sorted({x for s in a.values() for x in s})
    print('run=%s inject=%s' % (run.name, command))
    print(' central listen (from pre-inject INFO_DST): %s' % listen.most_common(4))
    print(' new SPDP destinations: %d (%s .. %s) covers_listen=%s' % (
        len(ports_new), ports_new[:2], ports_new[-2:], bool(set(ports_new) & set(listen))))
    print(' new SPDP times(s): %s' % ' '.join('%.2f' % t for t in a))
    print(' central SPDP times(s): %s' % ' '.join('%.2f' % t for t in b))
    print(' central SPDP destinations include new unicast port before first reply: %s' % sorted(
        {x for t, s in b.items() if 0 <= t <= 3.2 for x in s})[:8])
    sports = Counter((sp) for t, src, dst, sp, dp, q, subs in rows if q == n1)
    new_ports = sorted({dp for t, src, dst, sp, dp, q, subs in rows if src == '10.77.0.2' and any(k == 0x0e and bytes(d[:12]) == n1 for k, d in subs)})
    print(' central->new unicast ports: %s ; first at %s' % (new_ports[:4], next(('%.3f' % (t - t0) for t, src, dst, sp, dp, q, subs in rows
          if src == '10.77.0.2' and any(k == 0x0e and bytes(d[:12]) == n1 for k, d in subs)), None)))
    first_any = next(((t - t0, [r.label(k, d) for k, d in subs][:4], dst, dp) for t, src, dst, sp, dp, q, subs in rows
                      if src == '10.77.0.2' and t >= t0 + 0.17 and dp in new_ports), None)
    print(' first central packet to those ports after join: %s' % (first_any,))


if __name__ == '__main__':
    main()
