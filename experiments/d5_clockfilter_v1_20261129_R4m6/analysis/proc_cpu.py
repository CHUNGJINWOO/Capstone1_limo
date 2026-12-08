"""시험 중 프로세스별 CPU·상주 메모리 표본(읽기 전용, /proc). 사용: proc_cpu.py <D5_RUN 값> <출력.json> — 대상이 사라지거나 SIGINT면 끝낸다.
대상: 환경변수 D5_RUN이 그 값인 프로세스. 이름은 스크립트·실행 파일 이름만 남긴다(명령행·환경 값은 남기지 않음).
cpu_core는 '관측 구간 동안 평균 사용 코어 수'(1.0 = 코어 하나 전부)다."""
import json
import os
import signal
import sys
import time

run, out = sys.argv[1], sys.argv[2]
tick = os.sysconf('SC_CLK_TCK')
page = os.sysconf('SC_PAGE_SIZE')
stop = []
signal.signal(signal.SIGINT, lambda *_: stop.append(1))
signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
seen = {}
start = time.time()
empty_since = None
while not stop:
    found = 0
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            if ('D5_RUN=' + run).encode() not in open('/proc/%s/environ' % d, 'rb').read().split(b'\0'):
                continue
            st = open('/proc/%s/stat' % d).read().rsplit(') ', 1)[1].split()
            argv = open('/proc/%s/cmdline' % d, 'rb').read().split(b'\0')
        except OSError:
            continue
        found += 1
        name = next((os.path.basename(a.decode(errors='replace')) for a in argv if a.endswith(b'.py')), None) \
            or os.path.basename(argv[0].decode(errors='replace')) or '?'
        node = next((a.decode(errors='replace')[8:] for a in argv if a.startswith(b'__node:=')), None)
        name = (node or name)[:50]
        cpu = (int(st[11]) + int(st[12])) / tick
        rss = int(st[21]) * page // (1 << 20)
        now = time.time()
        r = seen.get(d)
        if r is None:
            seen[d] = {'name': name, 't0': now, 'c0': cpu, 't1': now, 'c1': cpu, 'rss_max_mib': rss}
        else:
            r.update(t1=now, c1=cpu, rss_max_mib=max(r['rss_max_mib'], rss), name=name)
    if found == 0 and seen:
        empty_since = empty_since or time.time()
        if time.time() - empty_since > 5:
            break
    else:
        empty_since = None
    if time.time() - start > 900:
        break
    time.sleep(2.0)
agg = {}
for r in seen.values():
    span = r['t1'] - r['t0']
    if span < 10:
        continue
    a = agg.setdefault(r['name'], {'procs': 0, 'cpu_core': 0.0, 'rss_max_mib': 0})
    a['procs'] += 1
    a['cpu_core'] += (r['c1'] - r['c0']) / span
    a['rss_max_mib'] += r['rss_max_mib']
json.dump({'run': run, 'processes': {k: {**v, 'cpu_core': round(v['cpu_core'], 3)} for k, v in sorted(agg.items(), key=lambda x: -x[1]['cpu_core'])}},
          open(out, 'w'), indent=1)
