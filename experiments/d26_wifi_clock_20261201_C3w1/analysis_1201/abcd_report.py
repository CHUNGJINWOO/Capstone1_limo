"""A~D 비교 보고(읽기 전용): 시계 프로브·게이트, 그림자, 관문 앞 원본 기록의 수신율·나이(수신−stamp, 같은 PC 시계), 링크 바이트, 코덱 오류, CPU.
사용: abcd_report.py <run 폴더>..."""
import json, sys, os, re
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
def pct(v, p): return float(np.percentile(v, p)) if len(v) else float('nan')
for R in sys.argv[1:]:
    name = os.path.basename(R)
    rows = [json.loads(l) for l in open(R + '/net_status.jsonl') if l.startswith('{')]
    seen, worst, ok, sok, sres, sh = set(), [], [], [], [], 0
    for r in rows:
        cs = r['adapter']['clock_sync'] or {}; hb = cs.get('hb') or {}
        ok.append(bool(cs.get('ok')))
        s = hb.get('shadow')
        if s: sok.append(bool(s.get('ok'))); sres.append(s.get('reason')); sh += bool(s.get('latched'))
        k = hb.get('probe_seq')
        if k is not None and k not in seen and hb.get('bound_lo_ns') is not None:
            seen.add(k); lo, hi = hb['bound_lo_ns'] / 1e6, hb['bound_hi_ns'] / 1e6; worst.append(max(abs(lo), abs(hi)))
    def streak(v, n):
        run = good = 0
        for b in v: run = run + 1 if b else 0; good = max(good, run)
        return good / n
    dt = (rows[-1]['t_mono'] - rows[0]['t_mono']) / max(len(rows) - 1, 1)
    out = ['== ' + name]
    out.append(' latest: 게이트 열림 %.1f%% (최장 %.1f s) | 프로브 %d, >20 ms %.1f%%' % (100 * np.mean(ok), streak(ok, 1) * dt, len(worst), 100 * np.mean([w > 20 for w in worst])))
    if sok:
        c = {x: sres.count(x) for x in set(sres)}
        out.append(' shadow interval_drift(권한 영향 없음): ok %.1f%% (최장 %.1f s), 래치 %d행, 사유 %s' % (100 * np.mean(sok), streak(sok, 1) * dt, sh, dict(sorted(c.items(), key=lambda x: -x[1])[:3])))
    ub = R + '/unverified_bag'
    if os.path.isdir(ub):
        rd = rosbag2_py.SequentialReader(); rd.open(rosbag2_py.StorageOptions(uri=ub, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
        ty = {t.name: t.type for t in rd.get_all_topics_and_types()}; acc = {}
        want = ['/unverified/scan', '/unverified/odom_nav2', '/unverified/tf', '/unverified/camera/depth/ldc']
        rd.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in ty]))
        while rd.has_next():
            n, d, rx = rd.read_next(); m = deserialize_message(d, get_message(ty[n]))
            h = m.transforms[0].header if n.endswith('/tf') else m.header
            acc.setdefault(n, []).append((rx, rx - (h.stamp.sec * 10**9 + h.stamp.nanosec), len(d)))
        t0 = min(v[0][0] for v in acc.values()); t1 = max(v[-1][0] for v in acc.values()); span = (t1 - t0) / 1e9
        for n, v in sorted(acc.items()):
            a = np.array(v, float); age = a[:, 1] / 1e6; gap = np.diff(a[:, 0]) / 1e9
            extra = '  %.0f KB' % (np.median(a[:, 2]) / 1024) if n.endswith('ldc') else ''
            out.append('  %-22s %5.1f Hz  age p50 %6.1f p99 %7.1f max %7.1f ms  최대 공백 %.2f s  >500ms %.1f%%' % (n[12:], len(a) / span, pct(age, 50), pct(age, 99), age.max(), gap.max() if len(gap) else 0, 100 * (age > 500).mean()) + extra)
    p = json.load(open(R + '/pcap_summary.json'))
    e = p['by_source'].get('10.77.0.1', {})
    out.append(' 링크 Edge→Central %.2f Mbit/s, %d pkt (%.0f s) | CPU 평균 %s%%' % (e.get('mean_mbit_s', 0), e.get('packets', 0), p['duration_s'], json.load(open(R + '/host_summary.json'))['cpu_pct']['mean']))
    errs = sum(1 for f in ('codec.log',) if os.path.exists(R + '/' + f) for l in open(R + '/' + f, errors='ignore') if re.search(r'Error|error|segfault|Cannot', l))
    out.append(' codec 로그 오류 줄 %d, 살아 있음 %s' % (errs, 'codec' in open(R + '/alive_at_end.txt').read() if os.path.exists(R + '/alive_at_end.txt') else '?'))
    print('\n'.join(out))
