#!/usr/bin/env python3
"""uafwatch 보고의 해제 역추적 주소와 커널 trap 주소를 '라이브러리 + 가장 가까운 공개 심볼 + 차이'로 바꾼다(읽기 전용).

사용:
  uafwatch_symbolize.py report <uafwatch 로그>...          # 로그 안의 MAPS로 free_bt 주소를 해석
  uafwatch_symbolize.py ktrap <라이브러리 경로> <ip hex> <매핑 시작 hex>   # 커널 'ip:… in lib[시작+크기]' 줄 해석
한계: 디버그 심볼이 없으면 공개(동적) 심볼만 보인다. static 함수 안의 주소는 앞선 공개 심볼 + 큰 차이로 나온다(차이가 크면 믿지 않는다).
단위: 주소·차이는 16진수.
"""
import bisect
import re
import subprocess
import sys

_cache = {}


def symbols(lib):
    if lib not in _cache:
        out = subprocess.run(['nm', '-DC', '--defined-only', lib], capture_output=True, text=True).stdout
        table = []
        for line in out.splitlines():
            parts = line.split(' ', 2)
            if len(parts) == 3:
                try:
                    table.append((int(parts[0], 16), parts[2]))
                except ValueError:
                    pass
        table.sort()
        _cache[lib] = table
    return _cache[lib]


def exec_segment(lib):
    """실행 가능한 LOAD 구간의 (파일 offset, 가상 주소). 커널은 이 구간의 매핑 시작을 보고한다."""
    out = subprocess.run(['readelf', '-lW', lib], capture_output=True, text=True).stdout
    for line in out.splitlines():
        m = re.match(r'\s*LOAD\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)\s+\S+\s+\S+\s+\S+\s+R E', line)
        if m:
            return int(m.group(1), 16), int(m.group(2), 16)
    raise SystemExit('no executable LOAD segment in %s' % lib)


def nearest(lib, vaddr):
    table = symbols(lib)
    i = bisect.bisect_right(table, (vaddr, '￿')) - 1
    if i < 0:
        return '?', 0
    return table[i][1], vaddr - table[i][0]


def ktrap(lib, ip, base):
    _off, vaddr = exec_segment(lib)
    v = vaddr + (ip - base)
    name, delta = nearest(lib, v)
    print('%s vaddr=%#x  %s +%#x' % (lib, v, name[:160], delta))


def report(paths):
    for path in paths:
        maps, in_maps = [], False
        for line in open(path, errors='replace'):
            line = line.rstrip('\n')
            if line.startswith('UAFWATCH MAPS BEGIN'):
                in_maps = True
            elif line.startswith('UAFWATCH MAPS END'):
                in_maps = False
            elif in_maps:
                m = re.match(r'([0-9a-f]+)-([0-9a-f]+) (\S+) ([0-9a-f]+) \S+ \S+\s+(/\S+)', line)
                if m:
                    maps.append((int(m.group(1), 16), int(m.group(2), 16), int(m.group(4), 16), m.group(5)))
            elif 'free_bt[' in line:
                addr = int(line.split('=')[-1], 16)
                hit = next((m for m in maps if m[0] <= addr < m[1]), None)
                if hit is None:
                    print(line, ' (매핑 없음)')
                    continue
                lib, file_off = hit[3], addr - hit[0] + hit[2]
                try:
                    seg_off, seg_vaddr = exec_segment(lib)
                    name, delta = nearest(lib, file_off - seg_off + seg_vaddr)
                    print('%s  %s  %s +%#x' % (line, lib.split('/')[-1], name[:120], delta))
                except SystemExit:
                    print('%s  %s +%#x(file)' % (line, lib.split('/')[-1], file_off))
            elif line.startswith('UAFWATCH'):
                print(line)


if __name__ == '__main__':
    if len(sys.argv) >= 3 and sys.argv[1] == 'report':
        report(sys.argv[2:])
    elif len(sys.argv) == 5 and sys.argv[1] == 'ktrap':
        ktrap(sys.argv[2], int(sys.argv[3], 16), int(sys.argv[4], 16))
    else:
        raise SystemExit(__doc__)
