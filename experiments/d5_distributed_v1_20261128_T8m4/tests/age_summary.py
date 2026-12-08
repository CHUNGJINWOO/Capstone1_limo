"""age_log.csv(채널,벽시각,나이 ms) 요약: 채널별 수·p50·p95·p99·최대, Depth 380 ms 이내 비율."""
import csv, sys, json
rows = {}
for ch, _, age in csv.reader(open(sys.argv[1])):
    rows.setdefault(ch, []).append(float(age))
out = {}
for ch, v in rows.items():
    v.sort()
    q = lambda p: round(v[min(len(v) - 1, int(p * len(v)))], 1)
    out[ch] = {'n': len(v), 'p50': q(0.5), 'p95': q(0.95), 'p99': q(0.99), 'max': round(v[-1], 1),
               'within_380ms_pct': round(100 * sum(x <= 380 for x in v) / len(v), 2)}
print(json.dumps(out))
