"""이름:pid 목록의 누적 CPU 초와 RSS 를 1 s 마다 jsonl 로 남긴다. SIGINT 로 끝."""
import json, os, signal, sys, time
out, specs = sys.argv[1], [a.split(':') for a in sys.argv[2:]]
stop = []
signal.signal(signal.SIGINT, lambda *a: stop.append(1))
hz = os.sysconf('SC_CLK_TCK')
with open(out, 'x') as f:
    while not stop:
        for name, pid in specs:
            try:
                s = open('/proc/%s/stat' % pid).read().rsplit(')', 1)[1].split()
                st = dict(l.split(':', 1) for l in open('/proc/%s/status' % pid) if ':' in l)
                f.write(json.dumps(dict(t=time.monotonic(), name=name, cpu_s=(int(s[11]) + int(s[12])) / hz, rss_mb=int(st['VmRSS'].split()[0]) / 1024)) + '\n')
            except (OSError, KeyError):
                f.write(json.dumps(dict(t=time.monotonic(), name=name, gone=True)) + '\n')
        f.flush(); time.sleep(1)
