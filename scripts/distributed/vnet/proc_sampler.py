#!/usr/bin/env python3
"""프로세스별 CPU·RSS 표본기 (1 s 간격, /proc만 읽음 — 외부 패키지 없음).

사용: proc_sampler.py out.csv name=cmdline_substring ...
CPU[%]는 직전 표본과의 (utime+stime) 차이 / 경과 시간 × 100 (코어 1개 = 100 %). RSS는 /proc/<pid>/status의 VmRSS.
같은 이름에 프로세스가 여럿이면(예: ros2 bag play의 파이썬 래퍼와 자식) 합산한다.
"""
import os
import sys
import time

TICK = os.sysconf("SC_CLK_TCK")


def scan(patterns):
    found = {k: [] for k in patterns}
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            cmd = open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\0", b" ").decode(errors="replace")
        except OSError:
            continue
        if "proc_sampler" in cmd:
            continue
        for k, sub in patterns.items():
            if sub in cmd:
                found[k].append(pid)
    return found


def cpu_ticks(pid):
    f = open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()
    return int(f[11]) + int(f[12])  # utime, stime (필드 14·15, ')' 뒤 기준 12·13번째)


def rss_kb(pid):
    for line in open(f"/proc/{pid}/status"):
        if line.startswith("VmRSS:"):
            return int(line.split()[1])
    return 0


def main():
    out = sys.argv[1]
    patterns = dict(a.split("=", 1) for a in sys.argv[2:])
    prev = {}
    with open(out, "w") as fh:
        fh.write("wall,name,pids,cpu_pct,rss_mb\n")
        t_prev = time.monotonic()
        while True:
            time.sleep(1.0)
            now = time.monotonic()
            dt = now - t_prev
            t_prev = now
            for name, pids in scan(patterns).items():
                tot, rss = 0, 0
                for p in pids:
                    try:
                        c = cpu_ticks(p)
                        rss += rss_kb(p)
                    except OSError:
                        continue
                    tot += c - prev.get(p, c)
                    prev[p] = c
                fh.write(f"{time.time():.3f},{name},{len(pids)},{100.0 * tot / TICK / dt:.1f},{rss / 1024:.1f}\n")
            fh.flush()


if __name__ == "__main__":
    main()
