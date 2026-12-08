"""커널 기록의 DDS 라이브러리 충돌을 (라이브러리, 적재 구간 기준 위치, 읽은 주소)로 묶는다. 사용: crash_signatures.py < kernel_dds_history.txt"""
import collections
import re
import sys

groups = collections.defaultdict(list)
for line in sys.stdin:
    m = re.match(r"(\S+) \S+ kernel: (?:traps: )?(\S+?)\[\d+\]:? (?:segfault at (\S+)|general protection fault)\s+ip[: ](\w+) .* in (lib\S*?(?:fastrtps|rmw_fastrtps)\S*?)\[(\w+)\+", line)
    if m:
        t, proc, at, ip, lib, base = m.groups()
        groups[(lib, hex(int(ip, 16) - int(base, 16)), '0x28' if at == '28' else 'other')].append((t[:16], proc))
for key, rows in sorted(groups.items(), key=lambda kv: -len(kv[1])):
    print(len(rows), key, dict(collections.Counter(t[:10] for t, _ in rows)), sorted({p for _, p in rows}))
    if key[2] == '0x28':
        print('   times:', sorted({t[5:] for t, _ in rows}))
