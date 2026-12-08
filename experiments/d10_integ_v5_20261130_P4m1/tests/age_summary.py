"""age_log.csv(채널,벽시각,나이 ms) 요약: 채널별 수·p50·p95·p99·최대, Depth 380 ms 이내 비율."""
import csv, sys, json
rows = {}
size = {}
for ch, t, age, *extra in csv.reader(open(sys.argv[1])):
    rows.setdefault(ch, []).append(float(age))
    if extra:
        size.setdefault(ch, []).append((float(t), int(extra[0])))
out = {}
for ch, v in rows.items():
    v.sort()
    q = lambda p: round(v[min(len(v) - 1, int(p * len(v)))], 1)
    out[ch] = {'n': len(v), 'p50': q(0.5), 'p95': q(0.95), 'p99': q(0.99), 'max': round(v[-1], 1),
               'within_380ms_pct': round(100 * sum(x <= 380 for x in v) / len(v), 2)}
for ch, v in size.items():                     # 흐름별 평균 크기와 응용 계층 대역(헤더·재전송 제외)
    dur = max(v[-1][0] - v[0][0], 1e-6)
    out[ch].update(hz=round((len(v) - 1) / dur, 1), bytes_mean=round(sum(b for _, b in v) / len(v)),
                   payload_mbit_s=round(sum(b for _, b in v) * 8 / dur / 1e6, 3))
print(json.dumps(out))
