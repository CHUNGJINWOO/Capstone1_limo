"""10 Mbit 반복 시험 표. 사용: bw_table.py <runs 폴더> <run 이름 접두>. 나이[ms]는 Central 수신 시각 기준(같은 호스트 시계),
선로량은 veth_e의 pcap(IP 길이) 합/구간, CPU[%]는 종료 시 프로세스 누적 CPU 시간/경과(초 단위 정수라 거칠다)."""
import csv
import glob
import json
import os
import sys

root, prefix = sys.argv[1], sys.argv[2]


def pct(a, q):
    a = sorted(a)
    return a[min(len(a) - 1, int(len(a) * q))] if a else None


print('| run | 판정 | odom p50/p99 | ldc p50/p99 | ldc Hz | Edge→C Mbit/s | IP 조각 | 명령 나이 p50/p99/최대 (n, ≥200 ms) | CPU% mock/codec/gate/net |')
print('|---|---|---|---|---|---|---|---|---|')
for d in sorted(glob.glob(os.path.join(root, prefix + '*'))):
    if not os.path.isdir(d):
        continue
    try:
        r = json.load(open(d + '/result.json'))['summary']
        ages = {}
        for row in csv.reader(open(d + '/age_log.csv')):
            ages.setdefault(row[0], []).append((float(row[1]), float(row[2])))
        o = [a for _, a in ages.get('odom', [])]
        l = [a for _, a in ages.get('ldc', [])]
        lt = [t for t, _ in ages.get('ldc', [])]
        hz = len(lt) / (max(lt) - min(lt)) if len(lt) > 1 else 0
        p = json.load(open(d + '/pcap_summary.json'))
        cmd = '-'
        if os.path.exists(d + '/cmd_age.csv'):
            c = [float(x.split(',')[1]) for x in open(d + '/cmd_age.csv') if x.strip()]
            cmd = '%.0f/%.0f/%.0f (%d, %d)' % (pct(c, .5), pct(c, .99), max(c), len(c), sum(v >= 200 for v in c)) if c else '측정 0건'
        cpu = {}
        if os.path.exists(d + '/resources.txt'):
            for line in open(d + '/resources.txt'):
                v = line.split()
                if v[:1] == ['proc'] and len(v) == 4 and int(v[3]):
                    cpu[v[1]] = 100.0 * int(v[2]) / int(v[3])
        cpus = '/'.join('%.0f' % cpu[k] if k in cpu else '-' for k in ('mock', 'codec', 'gate', 'net'))
        print('| %s | %d/%d | %.0f/%.0f | %s | %.1f | %.2f | %d | %s | %s |' % (
            os.path.basename(d), r.get('PASS', 0), r.get('PASS', 0) + r.get('FAIL', 0), pct(o, .5), pct(o, .99),
            '%.0f/%.0f' % (pct(l, .5), pct(l, .99)) if l else '-', hz, p['by_source']['10.77.0.1']['mean_mbit_s'], p['ip_fragments'], cmd, cpus))
    except Exception as e:                       # 결과가 없는 실행도 표에 남긴다
        print('| %s | 판독 실패: %s |' % (os.path.basename(d), type(e).__name__))
